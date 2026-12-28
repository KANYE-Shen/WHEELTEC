#include "common.hpp"
#include <std_srvs/srv/trigger.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <tf2/utils.h>
#include <deque>
#include <unordered_map>

namespace wheeltec_fusion {
using Grid = nav_msgs::msg::OccupancyGrid;
using Graph = visualization_msgs::msg::MarkerArray;
struct DepthKeyframe {
  double stamp;
  Pose odom, map;
  std::vector<cv::Point_<int16_t>> points;
  std::array<float, 64> floor{};
  int anchor = -1;
  Pose relative;
  std::vector<cv::Point2f> thin;
};
class PoseGraphMapFuserNode : public rclcpp::Node {
  using Trigger = std_srvs::srv::Trigger;
  rclcpp::Service<Trigger>::SharedPtr reset;
  tf2_ros::Buffer tf{get_clock()};
  tf2_ros::TransformListener listener{tf};
  rclcpp::Subscription<Grid>::SharedPtr maps;
  rclcpp::Subscription<Cloud>::SharedPtr clouds;
  rclcpp::Subscription<LaserScan>::SharedPtr scans, floors, silhouettes;
  LaserScan::ConstSharedPtr raw_scan;
  std::vector<Parallax> parallax;
  rclcpp::Subscription<Graph>::SharedPtr graph;
  rclcpp::Publisher<Grid>::SharedPtr output;
  Latency latency{create_publisher<Scalar>("/fusion/map_ms", 10)};
  double distance = declare_parameter("keyframe_min_dist_m", .10),
         yaw = declare_parameter("keyframe_min_yaw_rad", .12);
  double interval = declare_parameter("keyframe_max_interval_s", 1.);
  size_t capacity = declare_parameter("max_keyframes", 600);
  int confirm = declare_parameter("depth_confirm_hits", 2),
      carve = declare_parameter("dynamic_clear_passes", 4);
  double near = declare_parameter("min_fuse_range_m", .62),
         far = declare_parameter("max_fuse_range_m", 2.60);
  std::mutex mtx;
  std::deque<DepthKeyframe> frames;
  std::unordered_map<int, Pose> nodes;
  LaserScan::ConstSharedPtr floor;
  Grid::ConstSharedPtr raw;
  Pose origin;
  cv::Size size;
  double resolution = 0;
  std::vector<int> passes;
  std::vector<Evidence> evidence;

  Pose pose(const char *parent, const char *child,
            rclcpp::Time stamp = rclcpp::Time(0, 0, RCL_ROS_TIME)) {
    auto t = tf.lookupTransform(parent, child, stamp).transform;
    return {t.translation.x, t.translation.y, tf2::getYaw(t.rotation)};
  }
  void anchor(DepthKeyframe &f) {
    double best = .25;
    for (auto &[id, p] : nodes) {
      double d = p.distance(f.map);
      if (d < best) {
        best = d;
        f.anchor = id;
        f.relative = p.inverse() * f.map;
      }
    }
  }
  void updateGraph(const Graph &markers) {
    std::lock_guard lock(mtx);
    nodes.clear();
    for (auto &m : markers.markers) {
      if (m.action != m.ADD || m.type != m.SPHERE)
        continue;
      auto &p = m.pose.position;
      nodes[m.id] = {p.x, p.y, tf2::getYaw(m.pose.orientation)};
    }
    for (auto &f : frames)
      if (f.anchor < 0)
        anchor(f);
  }
  void capture(const Cloud &cloud) {
    double t = seconds(cloud.header.stamp);
    // Defer one frame for EKF interpolation at the original acquisition time.
    Pose odom, correction;
    try {
      odom = pose("odom_combined", "base_footprint", cloud.header.stamp);
      correction = pose("map", "odom_combined");
    } catch (const tf2::TransformException &) {
      return;
    }
    if (!frames.empty()) {
      auto &last = frames.back();
      if (t - last.stamp < interval && odom.distance(last.odom) < distance &&
          std::abs(std::remainder(odom.a - last.odom.a, 2 * CV_PI)) < yaw)
        return;
    }
    DepthKeyframe f{t, odom, correction * odom, {}, {}, -1, {}, {}};
    anchor(f);
    int radius = cvCeil(far / .03);
    cv::Mat1b used(2 * radius + 1, 2 * radius + 1, uint8_t(0));
    if (!cloud.data.empty()) {
      for (sensor_msgs::PointCloud2ConstIterator<float> it(cloud, "x"); it != it.end(); ++it) {
        double r2 = it[0] * it[0] + it[1] * it[1];
        if (!std::isfinite(r2) || r2 < near * near || r2 > far * far)
          continue;
        int x = std::lround(it[0] / .03), y = std::lround(it[1] / .03);
        if (std::abs(x) > radius || std::abs(y) > radius)
          continue;
        if (used(y + radius, x + radius))
          continue;
        used(y + radius, x + radius) = 1;
        f.points.emplace_back(x, y);
      }
    }
    if (floor && floor->header.stamp == cloud.header.stamp && floor->ranges.size() == 64)
      std::copy_n(floor->ranges.begin(), 64, f.floor.begin());
    // Keep the original acquisition transform and the same graph anchor as
    // depth. One scan can contribute at most one vote per cell and keyframe.
    if (raw_scan && std::abs(seconds(raw_scan->header.stamp) - t) < .2) {
      auto scan = std::move(raw_scan);
      try {
        auto laser = odom.inverse() * pose("odom_combined", "laser", scan->header.stamp);
        for (size_t i = 2; i + 2 < scan->ranges.size(); ++i) {
          float r = scan->ranges[i];
          if (!(r > scan->range_min && r < scan->range_max) || !thinReturn(scan->ranges, i))
            continue;
          double a = scan->angle_min + i * scan->angle_increment;
          f.thin.emplace_back(laser.apply(r * cos(a), r * sin(a)));
        }
      } catch (const tf2::TransformException &) {
        // The laser may be ahead of EKF interpolation. Retain the depth frame.
      }
    }
    frames.push_back(std::move(f));
    if (frames.size() > capacity)
      frames.pop_front();
  }
  cv::Point cell(cv::Point2d p) const {
    return {cvFloor(p.x / resolution), cvFloor(p.y / resolution)};
  }
  int index(cv::Point p) const { return p.y * size.width + p.x; }
  template <class Fn> void ray(Pose p, double angle, double from, double to, Fn visit) const {
    if (to <= from)
      return;
    auto at = [&](double r) { return cell({p.x + r * cos(angle), p.y + r * sin(angle)}); };
    cv::LineIterator line(size, at(from), at(to), 8);
    for (int i = 0; i < line.count; i++, ++line)
      visit(index(line.pos()));
  }
  void trace(const LaserScan &scan) {
    if (!raw)
      return;
    Pose p;
    try {
      p = origin * pose("map", "odom_combined") * pose("odom_combined", "laser", scan.header.stamp);
    } catch (const tf2::TransformException &) {
      return;
    }
    std::vector<uint8_t> through(passes.size());
    double angle = p.a + scan.angle_min;
    for (float r : scan.ranges) {
      if (std::isfinite(r) && r >= scan.range_min && r <= scan.range_max) {
        ray(p, angle, 0, r - .15, [&](int i) {
          if (through[i] == 0)
            through[i] = 1;
        });
        auto end = cell({p.x + r * cos(angle), p.y + r * sin(angle)});
        if (end.inside(cv::Rect({}, size)))
          through[index(end)] = 2;
      }
      angle += scan.angle_increment;
    }
    for (size_t i = 0; i < passes.size(); ++i) {
      if (through[i] == 2)
        passes[i] = 0;
      else if (through[i] && raw->data[i] >= 50)
        passes[i] = std::min(carve, passes[i] + 1);
    }
  }
  bool isolated(int i) const {
    int x = i % size.width, y = i / size.width;
    for (int j = std::max(0, y - 1); j <= std::min(size.height - 1, y + 1); j++)
      for (int k = std::max(0, x - 1); k <= std::min(size.width - 1, x + 1); k++) {
        int n = j * size.width + k;
        if (i != n && raw->data[n] >= 50)
          return false;
      }
    return true;
  }
  void fuse(Grid::ConstSharedPtr m) {
    auto start = Clock::now();
    Pose correction;
    try {
      correction = pose("map", "odom_combined");
    } catch (const tf2::TransformException &) {
      return;
    }
    std::lock_guard lock(mtx);
    if (!raw || m->info.width != raw->info.width || m->info.height != raw->info.height ||
        m->info.origin != raw->info.origin || m->info.resolution != resolution) {
      cv::Size next_size{int(m->info.width), int(m->info.height)};
      const auto &p = m->info.origin;
      auto next_origin = Pose{p.position.x, p.position.y, tf2::getYaw(p.orientation)}.inverse();
      if (raw)
        passes = remapPasses(passes, size.width, resolution, next_size, m->info.resolution,
                             next_origin * origin.inverse());
      else
        passes.assign(m->data.size(), 0);
      size = next_size;
      origin = next_origin;
      resolution = m->info.resolution;
    }
    raw = m;
    auto grid = std::make_unique<Grid>(*raw);
    evidence.assign(passes.size(), {});
    if (silhouettes)
      parallax.assign(m->data.size(), {});
    int frame = 0;
    for (auto &f : frames) {
      ++frame;
      auto node = nodes.find(f.anchor);
      f.map = node == nodes.end() ? correction * f.odom : node->second * f.relative;
      auto p = origin * f.map;
      for (auto pt : f.thin) {
        auto q = cell(p.apply(pt.x, pt.y));
        if (q.inside(cv::Rect({}, size)))
          parallax[index(q)].observe(frame, p);
      }
      for (auto pt : f.points) {
        auto q = cell(p.apply(.03 * pt.x, .03 * pt.y));
        if (q.inside(cv::Rect({}, size)))
          evidence[index(q)].hit(frame, carve);
      }
      for (size_t i = 0; i < f.floor.size(); i++)
        ray(p, p.a + (i - 31.5) * 58.4 * CV_PI / (180 * 64), .65, f.floor[i],
            [&](int k) { evidence[k].clear(frame); });
    }
    for (size_t i = 0; i < passes.size(); ++i) {
      auto &value = grid->data[i];
      if (value < 50)
        passes[i] = 0;
      value = evidence[i].fuse(value, value >= 50 && evidence[i].free >= 2 && isolated(i),
                               passes[i], confirm, carve);
      if (silhouettes && parallax[i].confirmed())
        value = 100;
    }
    output->publish(std::move(grid));
    latency.record(start, get_logger());
  }
  Cloud::ConstSharedPtr pending;
  LaserScan::ConstSharedPtr pending_scan, latest_floor;

public:
  explicit PoseGraphMapFuserNode(const rclcpp::NodeOptions &options) : Node("map_fuser", options) {
    reset = create_service<Trigger>("/fusion/reset", [this](Trigger::Request::SharedPtr,
                                                           Trigger::Response::SharedPtr resp) {
      std::lock_guard lock(mtx);
      frames.clear();
      nodes.clear();
      passes.clear();
      evidence.clear();
      parallax.clear();
      raw.reset();
      pending.reset();
      pending_scan.reset();
      latest_floor.reset();
      floor.reset();
      raw_scan.reset();
      resolution = 0;
      size = {};
      origin = {};
      resp->success = true;
      resp->message = "fusion_reset";
    });
    auto qos = rclcpp::SensorDataQoS();
    // Humble only supports intra-process delivery for volatile endpoints.
    auto latched = rclcpp::QoS(1).reliable().transient_local();
    rclcpp::SubscriptionOptions sub;
    rclcpp::PublisherOptions pub;
    sub.use_intra_process_comm = pub.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    output = create_publisher<Grid>("/map", latched, pub);
    maps = create_subscription<Grid>(
        "/map_slam", latched, [this](Grid::ConstSharedPtr m) { fuse(m); }, sub);
    graph = create_subscription<Graph>("/slam_toolbox/graph_visualization", 10,
                                       [this](const Graph &m) { updateGraph(m); });
    floors = create_subscription<LaserScan>(
        "/fusion/floor_ranges", qos, [this](LaserScan::ConstSharedPtr m) {
          std::lock_guard lock(mtx);
          if (pending && pending->header.stamp == m->header.stamp)
            floor = m;
          latest_floor = m;
        });
    clouds =
        create_subscription<Cloud>("/fusion/static_points", qos, [this](Cloud::ConstSharedPtr m) {
          std::lock_guard lock(mtx);
          if (pending)
            capture(*pending);
          pending = m;
          floor = latest_floor;
        });
    if (declare_parameter("confirm_thin_returns", false))
      silhouettes = create_subscription<LaserScan>("/scan", qos, [this](LaserScan::ConstSharedPtr m) {
        std::lock_guard lock(mtx);
        raw_scan = m;
      });
    scans =
        create_subscription<LaserScan>("/scan_static", qos, [this](LaserScan::ConstSharedPtr m) {
          std::lock_guard lock(mtx);
          if (pending_scan)
            trace(*pending_scan);
          pending_scan = m;
        });
  }
};
} // namespace wheeltec_fusion
RCLCPP_COMPONENTS_REGISTER_NODE(wheeltec_fusion::PoseGraphMapFuserNode)
