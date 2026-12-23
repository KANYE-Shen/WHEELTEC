#pragma once
#include "fusion.hpp"
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#if __has_include(<tf2_ros/buffer.hpp>)
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#else
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#endif
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/float64.hpp>

namespace wheeltec_fusion {
using namespace sensor_msgs::msg;
using Scalar = std_msgs::msg::Float64;
using Clock = std::chrono::steady_clock;
using Cloud = PointCloud2;
using Stamp = builtin_interfaces::msg::Time;
inline double seconds(const Stamp &s) { return s.sec + 1e-9 * s.nanosec; }

// Publish individual timings for benchmarking, log periodic window averages.
struct Latency {
  rclcpp::Publisher<Scalar>::SharedPtr pub;
  std::mutex mtx{};
  double total = 0;
  int count = 0;
  Clock::time_point since = Clock::now();
  void record(Clock::time_point start, rclcpp::Logger logger) {
    Scalar msg;
    auto end = Clock::now();
    msg.data = std::chrono::duration<double, std::milli>(end - start).count();
    std::lock_guard lock(mtx);
    pub->publish(msg);
    total += msg.data;
    ++count;
    if (end - since >= std::chrono::seconds(5)) {
      RCLCPP_INFO(logger, "%.3f ms/update (%d samples)", total / count, count);
      since = end;
      count = 0;
      total = 0;
    }
  }
};

inline bool imageValid(const Image &m) {
  return m.encoding == "16UC1" && !m.is_bigendian && m.step >= 2 * m.width &&
         m.data.size() >= m.height * m.step;
}
inline bool cameraTransform(tf2_ros::Buffer &tf, const char *target, tf2::Transform &transform) {
  try {
    tf2::fromMsg(
        tf.lookupTransform(target, "camera_depth_optical_frame", tf2::TimePointZero).transform,
        transform);
    return true;
  } catch (const tf2::TransformException &) {
    return false;
  }
}
} // namespace wheeltec_fusion
