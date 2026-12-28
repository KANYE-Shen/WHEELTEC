#include "common.hpp"
#include <nlohmann/json.hpp>
#include <std_msgs/msg/string.hpp>

namespace wheeltec_fusion {
using Text = std_msgs::msg::String;
class DynamicMaskNode : public rclcpp::Node {
  tf2_ros::Buffer tf{get_clock()};
  tf2_ros::TransformListener listener{tf};
  std::mutex mtx;
  tf2::Transform laser;
  CameraInfo::ConstSharedPtr info;
  std::vector<Person> boxes;
  double stamp = -1;
  double age = declare_parameter("box_max_age_s", .35);
  int pad = declare_parameter("box_pad_px", 10);
  double near = declare_parameter("depth_margin_near_m", .55),
         far = declare_parameter("depth_margin_far_m", .75);
  double angle = declare_parameter("lidar_angle_pad_rad", .06);
  double jump = declare_parameter("speckle_max_jump_m", .22),
         shadow = declare_parameter("shadow_min_angle_deg", 7.);
  rclcpp::Subscription<CameraInfo>::SharedPtr camera;
  rclcpp::Subscription<Text>::SharedPtr detections;
  rclcpp::Subscription<Image>::SharedPtr depth;
  rclcpp::Subscription<LaserScan>::SharedPtr scan;
  rclcpp::Publisher<Image>::SharedPtr images;
  rclcpp::Publisher<LaserScan>::SharedPtr scans;

  void detect(const Text &msg) {
    std::lock_guard lock(mtx);
    if (!info || !(info->k[0] > 0) || !cameraTransform(tf, "laser", laser))
      return;
    try {
      auto data = nlohmann::json::parse(msg.data);
      auto t = data.at("stamp").get<double>();
      if (data.at("frame_id") != "camera_depth_optical_frame" || t < stamp)
        return;
      std::vector<Person> next;
      for (auto &b : data.at("boxes")) {
        Person p{};
        p.left = b.at("u1").get<int>() - pad;
        p.right = b.at("u2").get<int>() + pad;
        p.top = b.at("v1").get<int>() - pad;
        p.bottom = b.at("v2").get<int>() + pad;
        p.depth = b.at("depth_m").get<float>();
        p.near = p.depth - near;
        p.far = p.depth + far;
        auto theta = [&](int u) {
          auto point = laser * tf2::Vector3((u - info->k[2]) * p.depth / info->k[0], 0, p.depth);
          return std::atan2(point.y(), point.x());
        };
        p.begin = theta(p.right) - angle;
        p.end = theta(p.left) + angle;
        next.push_back(p);
      }
      stamp = t;
      boxes = std::move(next);
    } catch (const nlohmann::json::exception &e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Invalid person boxes: %s", e.what());
    }
  }
  std::vector<Person> fresh(const Stamp &t) {
    std::lock_guard lock(mtx);
    if (std::abs(seconds(t) - stamp) <= age)
      return boxes;
    return {};
  }

public:
  explicit DynamicMaskNode(const rclcpp::NodeOptions &opts) : Node("dynamic_mask", opts) {
    auto qos = rclcpp::SensorDataQoS();
    images = create_publisher<Image>("/camera/depth/image_static", qos);
    scans = create_publisher<LaserScan>("/scan_static", 10);
    camera = create_subscription<CameraInfo>(
        "/camera/depth/camera_info", qos, [this](CameraInfo::ConstSharedPtr p) {
          std::lock_guard lock(mtx);
          info = std::move(p);
        });
    detections = create_subscription<Text>("/perception/person_boxes", 10,
                                           [this](const Text &m) { detect(m); });
    scan = create_subscription<LaserScan>("/scan", qos, [this](const LaserScan &m) {
      auto out = std::make_unique<LaserScan>(m);
      out->ranges =
          filterScan(m.ranges, m.angle_min, m.angle_increment, jump, shadow, fresh(m.header.stamp));
      scans->publish(std::move(out));
    });
    depth = create_subscription<Image>("/camera/depth/image_raw", qos.keep_last(1), [this](const Image &m) {
      if (!imageValid(m))
        return;
      auto out = std::make_unique<Image>(m);
      cv::Mat1w mm(m.height, m.width, reinterpret_cast<uint16_t *>(out->data.data()), m.step);
      for (auto &box : fresh(m.header.stamp))
        box.erase(mm);
      images->publish(std::move(out));
    });
  }
};
} // namespace wheeltec_fusion
RCLCPP_COMPONENTS_REGISTER_NODE(wheeltec_fusion::DynamicMaskNode)
