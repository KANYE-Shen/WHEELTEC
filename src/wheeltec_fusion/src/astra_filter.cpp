#include "common.hpp"
#include <std_srvs/srv/trigger.hpp>
#include <unordered_set>

namespace wheeltec_fusion {
class AstraObstacleFilterNode : public rclcpp::Node {
  using Trigger = std_srvs::srv::Trigger;
  rclcpp::Service<Trigger>::SharedPtr reset_ground;
  tf2_ros::Buffer tf{get_clock()};
  tf2_ros::TransformListener listener{tf};
  std::mutex mtx;
  cv::Mat_<Point> rays;
  Point origin;
  Plane plane;
  unsigned frames = 0;
  float param(const char *name, double value) { return declare_parameter(name, value); }
  float min_z = param("min_depth_m", .6), max_z = param("max_depth_m", 2.8);
  Features features{
      param("min_obstacle_height_m", .038), param("max_obstacle_height_m", .6),
      param("leg_min_span_m", .1),          param("leg_max_depth_spread_m", .06),
      param("clutter_max_height_m", .25),   int(declare_parameter("clutter_min_blob_px", 6))};
  float leaf = param("voxel_leaf_m", .03), limit = param("max_tilt_correction_deg", 5.);
  bool calibrate = declare_parameter("enable_ransac_ground", true);
  rclcpp::Subscription<CameraInfo>::SharedPtr camera;
  rclcpp::Subscription<Image>::SharedPtr raw, masked;
  rclcpp::Publisher<Cloud>::SharedPtr live, stat;
  rclcpp::Publisher<LaserScan>::SharedPtr floor;
  rclcpp::Publisher<Scalar>::SharedPtr tilt, support, drop;
  Latency latency{create_publisher<Scalar>("/fusion/astra_ms", 10)};
  void configure(const CameraInfo &info) {
    std::lock_guard lock(mtx);
    const auto &k = info.k;
    if (!rays.empty() || !info.width || !info.height || !(k[0] > 0 && k[4] > 0))
      return;
    tf2::Transform base;
    if (!cameraTransform(tf, "base_footprint", base))
      return;
    auto t = base.getOrigin();
    origin = {float(t.x()), float(t.y()), float(t.z())};
    rays.create(info.height, info.width);
    for (int y = 0; y < rays.rows; y++)
      for (int x = 0; x < rays.cols; x++) {
        auto v = base.getBasis() * tf2::Vector3((x - k[2]) / k[0], (y - k[5]) / k[4], 1);
        rays(y, x) = {float(v.x()), float(v.y()), float(v.z())};
      }
  }
  void process(const Image &m, bool is_static) {
    if (!imageValid(m))
      return;
    auto start = Clock::now();
    Plane ground;
    bool fit, report;
    {
      std::lock_guard lock(mtx);
      // Once configured, rays and origin are immutable for both image streams.
      if (rays.empty() || m.width != unsigned(rays.cols) || m.height != unsigned(rays.rows))
        return;
      ground = plane;
      fit = calibrate && (!ground.valid || (!is_static && frames % 30 == 0));
      report = !is_static && frames % 10 == 0;
      if (!is_static)
        ++frames;
    }
    cv::Mat_<Point> xyz(rays.size());
    cv::Mat1f depth(rays.size(), 0.f), height(rays.size(), 0.f);
    std::vector<Point> samples;
    int valid = 0, inliers = 0, drops = 0;
    for (int y = 0; y < rays.rows; y++) {
      auto row = reinterpret_cast<const uint16_t *>(m.data.data() + m.step * y);
      const bool measure = report && y >= rays.rows / 2;
      for (int x = 0; x < rays.cols; x++) {
        float z = row[x] * .001f;
        if (z < min_z)
          continue;
        // Measure against the wheel plane, not the fitted (possibly desk) plane.
        if (measure && row[x] <= 1800) {
          const float h = origin.z + rays(y, x).z * z;
          ++valid;
          inliers += std::abs(h) <= .08f;
          drops += h < -.15f;
        }
        if (z > max_z)
          continue;
        depth(y, x) = z;
        Point p = xyz(y, x) = origin + rays(y, x) * z;
        if (fit && y >= rays.rows / 2 && !(x % 5) && !(y % 4) && std::abs(p.z) <= .12f)
          samples.push_back(p);
      }
    }
    if (report) {
      // A blind frame supplies neither floor nor drop evidence.
      Scalar value;
      value.data = valid ? double(inliers) / valid : 0.;
      support->publish(value);
      value.data = valid ? double(drops) / valid : 0.;
      drop->publish(value);
    }
    if (fit) {
      bool updated;
      {
        std::lock_guard lock(mtx);
        updated = plane.fit(samples, limit);
        ground = plane;
      }
      if (updated) {
        Scalar value;
        value.data = ground.pitch();
        tilt->publish(value);
      }
    }
    for (int i = 0; i < rays.rows * rays.cols; i++)
      if (depth(i) > 0)
        height(i) = ground.height(xyz(i));
    auto mask = features.extract(height, depth);
    auto cloud = std::make_unique<Cloud>();
    cloud->header = m.header;
    cloud->header.frame_id = "base_footprint";
    cloud->height = 1;
    cloud->is_dense = true;
    sensor_msgs::PointCloud2Modifier fields(*cloud);
    fields.setPointCloud2FieldsByString(1, "xyz");
    fields.resize(cv::countNonZero(mask));
    // Allocate one slot even for an empty mask so the ROS iterator has storage.
    if (cloud->data.empty())
      fields.resize(1);
    sensor_msgs::PointCloud2Iterator<float> it(*cloud, "x");
    std::unordered_set<uint64_t> voxels;
    // Floor witnesses are separate from obstacles. A closer hit occludes the bin.
    constexpr int bins = 64;
    std::array<float, bins> seen{}, stop;
    stop.fill(2.5f);
    for (int x = 0; x < rays.cols; x++) {

      for (int y = 0; y < rays.rows; y++) {
        if (!depth(y, x))
          continue;
        Point p = xyz(y, x);
        if (is_static && (mask(y, x) || std::abs(height(y, x)) < .015)) {
          constexpr float fov = 58.4f * CV_PI / 180;
          int bin = std::clamp(int((std::atan2(p.y, p.x) / fov + .5f) * bins), 0, bins - 1);
          float r = std::sqrt(p.x * p.x + p.y * p.y);
          if (mask(y, x))
            stop[bin] = std::min(stop[bin], r - .10f);
          else if (std::abs(height(y, x)) < .015)
            seen[bin] = std::max(seen[bin], r);
        }
        if (!mask(y, x))
          continue;
        auto q = [&](float f) { return uint64_t(std::lround(f / leaf)) & 0xffff; };
        if (!voxels.insert((q(p.x) << 32) | (q(p.y) << 16) | q(p.z)).second)
          continue;
        it[0] = p.x;
        it[1] = p.y;
        it[2] = height(y, x);
        ++it;
      }
    }
    fields.resize(voxels.size());
    if (is_static) {
      auto free = std::make_unique<LaserScan>();
      free->header = cloud->header;
      free->range_min = .65;
      free->range_max = 2.5;
      free->angle_increment = 58.4 * CV_PI / 180 / bins;
      free->angle_max = (bins - 1) * .5 * free->angle_increment;
      free->angle_min = -free->angle_max;
      for (int i = 0; i < bins; i++)
        free->ranges.push_back(std::min(stop[i], seen[i]));
      floor->publish(std::move(free));
    }
    (is_static ? stat : live)->publish(std::move(cloud));
    latency.record(start, get_logger());
  }

public:
  explicit AstraObstacleFilterNode(const rclcpp::NodeOptions &options)
      : Node("astra_filter", options) {
    auto qos = rclcpp::SensorDataQoS();
    live = create_publisher<Cloud>("/fusion/obstacle_points", 10);
    stat = create_publisher<Cloud>("/fusion/static_points", 10);
    floor = create_publisher<LaserScan>("/fusion/floor_ranges", qos);
    tilt = create_publisher<Scalar>("/fusion/ground_pitch_deg", 10);
    support = create_publisher<Scalar>("/fusion/ground_inlier_ratio", 10);
    drop = create_publisher<Scalar>("/fusion/floor_drop_ratio", 10);
    reset_ground = create_service<Trigger>(
        "/fusion/reset_ground", [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr resp) {
          std::lock_guard lock(mtx);
          plane = Plane{};
          frames = 0;
          resp->success = true;
          resp->message = "ground_reset";
        });
    camera = create_subscription<CameraInfo>("/camera/depth/camera_info", qos,
                                             [this](const CameraInfo &m) { configure(m); });
    // Process the newest depth pair instead of draining old frames after a stall.
    qos.keep_last(1);
    raw = create_subscription<Image>("/camera/depth/image_raw", qos,
                                     [this](const Image &m) { process(m, false); });
    masked = create_subscription<Image>("/camera/depth/image_static", qos,
                                        [this](const Image &m) { process(m, true); });
  }
};
} // namespace wheeltec_fusion
RCLCPP_COMPONENTS_REGISTER_NODE(wheeltec_fusion::AstraObstacleFilterNode)
