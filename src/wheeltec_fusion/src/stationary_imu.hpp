#pragma once
#include <cmath>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace wheeltec_fusion {
// RDK sends wheel twist then IMU for each 20 Hz serial packet. The two
// stamps differ by 0.17–22.86 ms in the parked trace. Never use wheel yaw
// as a heading measurement: even a slow in-place turn must retain IMU yaw.
class StationaryImu {
  double wheel_time = -1, imu_time = -1, quiet_since = -1;
  bool wheels_stopped = false;
  double offset = 0, last_yaw = 0;

public:
  void wheel(double t, const geometry_msgs::msg::Twist &v) {
    wheels_stopped = t > wheel_time && v.linear.x == 0 && v.linear.y == 0 && v.angular.z == 0;
    if (!wheels_stopped)
      quiet_since = -1;
    wheel_time = t;
  }

  bool paired(double t) const {
    // Bursts can be only 5 ms apart. Never reuse an earlier packet's wheel twist.
    return imu_time < wheel_time && wheel_time <= t && t - wheel_time <= .030;
  }

  void correct(double t, sensor_msgs::msg::Imu &imu) {
    tf2::Quaternion q;
    tf2::fromMsg(imu.orientation, q);
    const double yaw = tf2::getYaw(q);
    const bool quiet = paired(t) && wheels_stopped && std::abs(imu.angular_velocity.z) < .008;
    if (t <= imu_time || t - imu_time > .15)
      quiet_since = -1;
    imu_time = t;
    if (!std::isfinite(yaw) || q.length2() == 0 || imu.orientation_covariance[0] == -1) {
      quiet_since = -1;
      return;
    }
    if (!quiet) {
      quiet_since = -1;
    } else if (quiet_since < 0) {
      quiet_since = t;
    } else if (t - quiet_since >= .5) {
      offset = last_yaw - yaw;
      imu.angular_velocity.z = 0;
    }
    // Keep the accumulated correction on release. Left multiplication
    // changes only world yaw, preserving live roll, pitch and sensor axes.
    last_yaw = std::remainder(yaw + offset, 2*M_PI);
    tf2::Quaternion turn;
    turn.setRPY(0, 0, offset);
    imu.orientation = tf2::toMsg(turn * q);
  }
};
} // namespace wheeltec_fusion
