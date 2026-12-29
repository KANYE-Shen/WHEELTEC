#pragma once

#include <algorithm>
#include <vector>
#include <karto_sdk/Karto.h>

namespace wheeltec_slam {

// Keep Karto's hit/pass counts, not a second occupancy model. A prefix can
// be reused only in exactly the same grid and at the same corrected poses.
class ScanGrid : public karto::OccupancyGrid {
public:
  using OccupancyGrid::ComputeDimensions;
  using OccupancyGrid::Update;
  using Point = karto::Vector2<double>;
  ScanGrid(int width, int height, const Point &origin, double resolution,
           int passes, double threshold)
    : OccupancyGrid(width, height, origin, resolution) {
    SetMinPassThrough(passes);
    SetOccupancyThreshold(threshold);
    CreateFromScans({});  // initialize native ray counters and their origin
  }
  bool reusable(int width, int height, const Point &origin,
                const std::vector<karto::Pose2> &poses) const {
    return width == GetWidth() && height == GetHeight() &&
      origin == GetCoordinateConverter()->GetOffset() &&
      poses.size() >= poses_.size() &&
      std::equal(poses_.begin(), poses_.end(), poses.begin());
  }
  std::size_t size() const { return poses_.size(); }
  void append(const karto::LocalizedRangeScan &source, const karto::Pose2 &pose) {
    // A loop closure can change the live scan's projected points as we
    // render. Project its immutable ranges at the pose of this snapshot.
    karto::LocalizedRangeScan scan(source.GetSensorName(), source.GetRangeReadingsVector());
    scan.SetCorrectedPose(pose);
    AddScan(&scan);
    poses_.push_back(pose);
  }
private:
  std::vector<karto::Pose2> poses_;
};
}
