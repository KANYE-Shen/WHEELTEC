#include <chrono>
#include <memory>
#include <mutex>
#include <new>
#include <stdexcept>
#include <std_srvs/srv/trigger.hpp>
#include <sys/resource.h>
#include "slam_toolbox/slam_toolbox_async.hpp"
#include "wheeltec_slam/motion_gate.hpp"

using std_srvs::srv::Trigger;
using toolbox_types::NEW_MEASUREMENTS;

class MotionGatedSlam : public slam_toolbox::AsynchronousSlamToolbox {
public:
  explicit MotionGatedSlam(const rclcpp::NodeOptions &options)
    : AsynchronousSlamToolbox(options) {}
  void configure() override {
    AsynchronousSlamToolbox::configure();
    // Humble's outer distance-only filter must stay zero for pure rotation.
    if (get_parameter("minimum_travel_distance").as_double() != 0.)
      throw std::invalid_argument("motion_gated_slam requires minimum_travel_distance=0");
    gate_ = wheeltec_slam::MotionGate(
      declare_parameter<double>("stationary_keyframe_distance", .03),
      get_parameter("minimum_travel_heading").as_double());
    if (declare_parameter("start_paused", false)) {
      state_.set(NEW_MEASUREMENTS, true);
      set_parameter({"paused_new_measurements", true});
      rebase_ = true;
      // Humble's TF loop waits for a scan header. Keep standby TF independent
      // of sensor timestamps, and respect the no-TF simulation baseline.
      const double period = get_parameter("transform_publish_period").as_double();
      if (period > 0) {
        standby_ = create_wall_timer(std::chrono::duration<double>(period), [this] {
          std::lock_guard lock(scan_mutex_);
          if (!standby_) return;
          geometry_msgs::msg::TransformStamped msg;
          msg.header.frame_id = map_frame_;
          msg.child_frame_id = odom_frame_;
          msg.header.stamp = now() + transform_timeout_;
          msg.transform.rotation.w = 1.;
          tfB_->sendTransform(msg);
        });
      }
    }
    reset_ = create_service<Trigger>("slam_toolbox/reset",
      [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr resp) {
        resetMap();
        resp->success = true;
        resp->message = "reset";
      });
  }
  void stopWorkers() {
    // Humble helpers retain the node, so its destructor may never join the
    // map thread. Finish TF callbacks and grid reads before Karto statics die.
    tfL_.reset();
    for (auto &worker : threads_) worker->join();
    threads_.clear();
  }
protected:
  void laserCallback(sensor_msgs::msg::LaserScan::ConstSharedPtr scan) override {
    // TF-ready callbacks can run on the listener thread, outside the executor.
    std::lock_guard lock(scan_mutex_);
    if (rclcpp::Time(scan->header.stamp) < reset_time_) return;
    // shouldProcessScan() accepts the first scan before checking pause in Humble.
    if (first_measurement_ && isPaused(NEW_MEASUREMENTS)) return;
    standby_.reset();
    AsynchronousSlamToolbox::laserCallback(scan);
  }
  karto::LocalizedRangeScan *addScan(karto::LaserRangeFinder *laser,
      const sensor_msgs::msg::LaserScan::ConstSharedPtr &scan,
      karto::Pose2 &pose) override {
    const double x = pose.GetX(), y = pose.GetY(), yaw = pose.GetHeading();
    if (!gate_.accepts(x, y, yaw)) return nullptr;
    if (rebase_) reprocessing_transform_ = smapper_->toTfPose(pose).inverse();
    auto *added = SlamToolbox::addScan(laser, scan, pose);
    if (added) {
      rebase_ = false;
      gate_.commit(x, y, yaw);
    }
    return added;
  }
  bool deserializePoseGraphCallback(
      const std::shared_ptr<rmw_request_id_t> header,
      const std::shared_ptr<slam_toolbox::srv::DeserializePoseGraph::Request> request,
      std::shared_ptr<slam_toolbox::srv::DeserializePoseGraph::Response> response) override {
    std::lock_guard lock(scan_mutex_);
    const bool ok = AsynchronousSlamToolbox::deserializePoseGraphCallback(header, request, response);
    if (ok) {
      rebase_ = false;
      gate_.reset();
    }
    return ok;
  }
private:
  void resetMap() {
    scan_filter_->clear();
    std::lock_guard lock(scan_mutex_);
    boost::mutex::scoped_lock mapper_lock(smapper_mutex_);
    boost::mutex::scoped_lock pose_lock(pose_mutex_);
    boost::mutex::scoped_lock tf_lock(map_to_odom_mutex_);
    reset_time_ = now();
    solver_->Reset();
    smapper_->Reset();
    dataset_ = std::make_unique<karto::Dataset>();
    lasers_.clear();
    closure_assistant_->clearMovedNodes();
    // Humble's assistant borrows this address; ScanHolder has no clear().
    if (enable_interactive_mode_) {
      scan_holder_->~ScanHolder();
      new (scan_holder_.get()) laser_utils::ScanHolder(lasers_);
    }
    processor_type_ = toolbox_types::PROCESS;
    process_near_pose_.reset();
    first_measurement_ = rebase_ = true;
    gate_.reset();
    map_to_odom_.setIdentity();
    reprocessing_transform_.setIdentity();
    // Replace the transient-local desk map without treating it as a real scan.
    map_.map.data.clear();
    map_.map.info.width = map_.map.info.height = 0;
    auto blank = map_.map;
    blank.header.stamp = reset_time_;
    blank.info.origin = geometry_msgs::msg::Pose{};
    blank.info.origin.orientation.w = 1.;
    blank.info.width = blank.info.height = 1;
    blank.data = {-1};
    sst_->publish(blank);
    sstm_->publish(blank.info);
    state_.set(toolbox_types::PROCESSING, false);
    state_.set(NEW_MEASUREMENTS, false);
    set_parameter({"paused_processing", false});
    set_parameter({"paused_new_measurements", false});
  }
  std::mutex scan_mutex_;
  rclcpp::Time reset_time_{0, 0, RCL_ROS_TIME};
  rclcpp::TimerBase::SharedPtr standby_;
  rclcpp::Service<Trigger>::SharedPtr reset_;
  bool rebase_ = false;
  wheeltec_slam::MotionGate gate_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  struct rlimit limit;
  if (getrlimit(RLIMIT_STACK, &limit) != 0) return 2;
  if (limit.rlim_cur < 40000000) {
    limit.rlim_cur = 40000000;
    if (setrlimit(RLIMIT_STACK, &limit) != 0) return 2;
  }
  auto node = std::make_shared<MotionGatedSlam>(rclcpp::NodeOptions());
  node->configure();
  node->loadPoseGraphByParams();
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  node->stopWorkers();
  return 0;
}
