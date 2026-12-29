#include "common.hpp"
#include "stationary_imu.hpp"
#include <nav_msgs/msg/odometry.hpp>

namespace wheeltec_fusion {
class StationaryImuNode : public rclcpp::Node {
  using Odom = nav_msgs::msg::Odometry;
  StationaryImu filter;
  rclcpp::Subscription<Odom>::SharedPtr wheels;
  rclcpp::Subscription<Imu>::SharedPtr raw;
  rclcpp::Publisher<Imu>::SharedPtr corrected;
  Imu::UniquePtr pending;
  rclcpp::TimerBase::SharedPtr timeout;

  void publish() {
    if (!pending)
      return;
    timeout->cancel();
    filter.correct(seconds(pending->header.stamp), *pending);
    corrected->publish(std::move(pending));
  }

public:
  explicit StationaryImuNode(const rclcpp::NodeOptions &opts) : Node("stationary_imu", opts) {
    corrected = create_publisher<Imu>("/imu/stationary_corrected", 10);
    // Callbacks share the default mutually exclusive group. Usually odom
    // arrives first; allow one pending IMU for reversed DDS delivery, but
    // never stall IMU output on missing wheels.
    timeout = create_wall_timer(std::chrono::milliseconds(15), [this] { publish(); });
    timeout->cancel();
    wheels = create_subscription<Odom>("/odom", rclcpp::SensorDataQoS(), [this](const Odom &m) {
      filter.wheel(seconds(m.header.stamp), m.twist.twist);
      if (pending && filter.paired(seconds(pending->header.stamp)))
        publish();
    });
    raw = create_subscription<Imu>("/imu/data_raw", rclcpp::SensorDataQoS(), [this](Imu::UniquePtr m) {
      publish();
      pending = std::move(m);
      if (filter.paired(seconds(pending->header.stamp)))
        publish();
      else
        timeout->reset();
    });
  }
};
} // namespace wheeltec_fusion
RCLCPP_COMPONENTS_REGISTER_NODE(wheeltec_fusion::StationaryImuNode)
