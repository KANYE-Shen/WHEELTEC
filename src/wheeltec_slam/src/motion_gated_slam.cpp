#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <new>
#include <stdexcept>
#include <std_srvs/srv/trigger.hpp>
#include <sys/resource.h>
#include <utility>
#include "slam_toolbox/slam_toolbox_async.hpp"
#include "wheeltec_slam/motion_gate.hpp"
#include "wheeltec_slam/scan_grid.hpp"

using std_srvs::srv::Trigger;
using toolbox_types::NEW_MEASUREMENTS;

class MotionGatedSlam : public slam_toolbox::AsynchronousSlamToolbox {
  using Scan = sensor_msgs::msg::LaserScan::ConstSharedPtr;
  using Grid = wheeltec_slam::ScanGrid;
public:
  explicit MotionGatedSlam(const rclcpp::NodeOptions &options)
    : AsynchronousSlamToolbox(options) {}
  void configure() override {
    // Humble's configure() unconditionally starts its non-virtual full-map
    // loop. Use the same SDK wiring but schedule raster work separately.
    setParams();
    setROSInterfaces();
    setSolver();
    auto node = shared_from_this();
    laser_assistant_ = std::make_unique<laser_utils::LaserAssistant>(node, tf_.get(), base_frame_);
    pose_helper_ = std::make_unique<pose_utils::GetPoseHelper>(tf_.get(), base_frame_, odom_frame_);
    scan_holder_ = std::make_unique<laser_utils::ScanHolder>(lasers_);
    if (use_map_saver_) map_saver_ = std::make_unique<map_saver::MapSaver>(node, map_name_);
    closure_assistant_ = std::make_unique<loop_closure_assistant::LoopClosureAssistant>(
      node, smapper_->getMapper(), scan_holder_.get(), state_, processor_type_);
    reprocessing_transform_.setIdentity();
    map_.map.header.frame_id = map_frame_;
    map_.map.info.resolution = resolution_;
    const auto period = declare_parameter("transform_publish_period", .05);
    const auto interval = declare_parameter("map_update_interval", 10.);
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
      if (period > 0) {
        standby_ = create_wall_timer(std::chrono::duration<double>(period), [this] {
          auto lock = mapperLock();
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
    threads_.push_back(std::make_unique<boost::thread>([this, period] { publishTransformLoop(period); }));
    threads_.push_back(std::make_unique<boost::thread>([this] { matchScans(); }));
    threads_.push_back(std::make_unique<boost::thread>([this, interval] {
      rclcpp::Rate rate(1. / interval);
      while (rclcpp::ok()) {
        publishGrid();
        rate.sleep();
      }
    }));
  }
  void stopWorkers() {
    // Humble helpers retain the node, so its destructor may never join the
    // map thread. Finish TF callbacks and grid reads before Karto statics die.
    tfL_.reset();
    {
      std::lock_guard lock(ready_mutex_);
      ready_.notify_one();
    }
    for (auto &worker : threads_) worker->join();
    threads_.clear();
  }
protected:
  void laserCallback(Scan scan) override {
    // The three-slot MessageFilter waits for TF. Only coalesce *after*
    // readiness: the callback can run on the TF listener itself.
    std::lock_guard lock(ready_mutex_);
    if (rclcpp::Time(scan->header.stamp) <= newest_) return;
    newest_ = scan->header.stamp;
    pending_ = std::move(scan);
    ready_.notify_one();
  }
  bool serializePoseGraphCallback(
      const std::shared_ptr<rmw_request_id_t> header,
      const std::shared_ptr<slam_toolbox::srv::SerializePoseGraph::Request> request,
      std::shared_ptr<slam_toolbox::srv::SerializePoseGraph::Response> response) override {
    auto lock = mapperLock();
    return SlamToolbox::serializePoseGraphCallback(header, request, response);
  }
  bool deserializePoseGraphCallback(
      const std::shared_ptr<rmw_request_id_t> header,
      const std::shared_ptr<slam_toolbox::srv::DeserializePoseGraph::Request> request,
      std::shared_ptr<slam_toolbox::srv::DeserializePoseGraph::Response> response) override {
    auto lock = mapperLock();
    std::lock_guard dataset(dataset_mutex_);
    // The SDK publishes the loaded grid before returning, even though it
    // has not yet seen a scan in the new frame. Don't carry the old stamp.
    auto *previous = smapper_->getMapper();
    std_msgs::msg::Header saved;
    {
      boost::mutex::scoped_lock tf_lock(map_to_odom_mutex_);
      std::swap(saved, scan_header);
    }
    const bool ok = AsynchronousSlamToolbox::deserializePoseGraphCallback(header, request, response);
    if (previous != smapper_->getMapper()) {
      clearScans();
      rebase_ = false;
    } else {
      // Humble also acknowledges empty paths and failed reads.
      boost::mutex::scoped_lock tf_lock(map_to_odom_mutex_);
      scan_header = std::move(saved);
    }
    return ok;
  }
private:
  // A scan can always be ready on a busy board. Queue lock acquisition so
  // a waiting grid or service goes before the matcher takes another turn.
  std::unique_lock<std::mutex> mapperLock() {
    std::lock_guard next(next_mapper_);
    return std::unique_lock<std::mutex>(scan_mutex_);
  }

  void matchScans() {
    while (rclcpp::ok()) {
      std::unique_lock queue(ready_mutex_);
      ready_.wait(queue, [this] { return pending_ || !rclcpp::ok(); });
      if (!rclcpp::ok()) return;
      auto scan = std::move(pending_);
      queue.unlock();
      auto lock = mapperLock();
      rclcpp::Time stamp = scan->header.stamp;
      if (stamp <= reset_time_ || now() - stamp > transform_timeout_ ||
          isPaused(NEW_MEASUREMENTS)) continue;
      karto::Pose2 pose;
      if (!pose_helper_->getOdomPose(pose, stamp)) continue;
      auto *laser = laserFor(scan);
      if (!laser) continue;
      const double x = pose.GetX(), y = pose.GetY(), yaw = pose.GetHeading();
      if (shouldProcessScan(scan, pose) && gate_.accepts(x, y, yaw)) {
        if (rebase_) reprocessing_transform_ = smapper_->toTfPose(pose).inverse();
        if (!SlamToolbox::addScan(laser, scan, pose)) continue;
        rebase_ = false;
        gate_.commit(x, y, yaw);
        keyframe_stamp_ = stamp;
      }
      if (keyframe_stamp_.nanoseconds() == 0) continue;
      standby_.reset();
      // Publish the real, processed scan time (including sub-threshold
      // motion), never the arrival time or the time a grid finished.
      boost::mutex::scoped_lock tf_lock(map_to_odom_mutex_);
      scan_header = scan->header;
    }
  }

  karto::LaserRangeFinder *laserFor(const Scan &scan) {
    auto it = lasers_.find(scan->header.frame_id);
    if (it != lasers_.end()) return it->second.getLaser();
    std::lock_guard lock(dataset_mutex_);  // Karto registers new sensors globally.
    return getLaser(scan);
  }

  void publishGrid() {
    auto lock = mapperLock();
    if (!isPaused(toolbox_types::VISUALIZING_GRAPH)) closure_assistant_->publishGraph();
    if (!sst_->get_subscription_count()) return;
    auto *mapper = smapper_->getMapper();
    const auto scans = mapper->GetAllProcessedScans();
    if (scans.empty()) return;
    std::vector<karto::Pose2> poses;
    poses.reserve(scans.size());
    for (auto *scan : scans) poses.push_back(scan->GetCorrectedPose());
    int width, height;
    Grid::Point origin;
    Grid::ComputeDimensions(scans, resolution_, width, height, origin);
    if (!grid_ || !grid_->reusable(width, height, origin, poses)) {
      grid_ = std::make_shared<Grid>(width, height, origin, resolution_,
        mapper->getParamMinPassThrough(), mapper->getParamOccupancyThreshold());
    }
    auto grid = grid_;
    if (grid->size() < scans.size()) {
      const auto stamp = keyframe_stamp_;
      lock.unlock();
      // Matching never waits for tracing. Only reset/replace must wait
      // for the currently borrowed Karto scan and its sensor.
      for (size_t i = grid->size(); i < scans.size(); ++i) {
        std::lock_guard borrow(dataset_mutex_);
        if (grid != grid_ || !rclcpp::ok()) return;
        grid->append(*scans[i], poses[i]);
      }
      grid->Update();
      nav_msgs::msg::OccupancyGrid next;
      next.header.frame_id = map_frame_;
      next.header.stamp = stamp;
      next.info.resolution = resolution_;
      vis_utils::toNavMap(grid.get(), next);
      lock = mapperLock();
      if (grid != grid_) return;  // reset or graph replacement
      boost::mutex::scoped_lock mapper_lock(smapper_mutex_);
      map_.map = std::move(next);
    }
    // Depth fusion and dynamic route costs still tick on an unchanged laser map.
    sst_->publish(map_.map);
    sstm_->publish(map_.map.info);
  }

  void clearScans() {
    std::lock_guard lock(ready_mutex_);
    pending_.reset();
    newest_ = reset_time_ = now();
    keyframe_stamp_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    gate_.reset();
    grid_.reset();
  }

  void resetMap() {
    scan_filter_->clear();
    auto lock = mapperLock();
    std::lock_guard dataset(dataset_mutex_);
    boost::mutex::scoped_lock mapper_lock(smapper_mutex_);
    boost::mutex::scoped_lock pose_lock(pose_mutex_);
    boost::mutex::scoped_lock tf_lock(map_to_odom_mutex_);
    clearScans();
    standby_.reset();
    scan_header = std_msgs::msg::Header();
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
  std::mutex next_mapper_, scan_mutex_, ready_mutex_, dataset_mutex_;
  std::condition_variable ready_;
  Scan pending_;
  std::shared_ptr<Grid> grid_;
  rclcpp::Time reset_time_{0, 0, RCL_ROS_TIME}, newest_{reset_time_}, keyframe_stamp_{reset_time_};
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
