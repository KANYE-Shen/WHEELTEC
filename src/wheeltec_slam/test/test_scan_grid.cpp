#include <memory>
#include <stdexcept>
#include "wheeltec_slam/scan_grid.hpp"

using wheeltec_slam::ScanGrid;
using namespace karto;

int main() {
  Dataset sensors;
  auto *laser = LaserRangeFinder::CreateLaserRangeFinder(LaserRangeFinder_Custom, Name("test"));
  sensors.Add(laser);
  laser->SetOffsetPose(Pose2(.03163, .00009, 0));
  laser->SetRangeThreshold(4.);
  RangeReadingsVector ranges(laser->GetNumberOfRangeReadings(), 3.);
  for (size_t i = 0; i < ranges.size(); i += 5) ranges[i] = 5.;
  LocalizedRangeScan outer(laser->GetName(), ranges);
  LocalizedRangeScan inner(laser->GetName(), RangeReadingsVector(ranges.size(), 1.));
  outer.SetCorrectedPose(Pose2(0, 0, 0));
  inner.SetCorrectedPose(Pose2(.1, .1, .2));
  LocalizedRangeScanVector scans{&outer, &outer, &outer, &inner, &inner, &inner};
  int w, h;
  ScanGrid::Point origin;
  ScanGrid::ComputeDimensions(scans, .05, w, h, origin);
  ScanGrid grid(w, h, origin, .05, 2, .1);
  std::vector<Pose2> poses;
  for (auto *scan : scans) poses.push_back(scan->GetCorrectedPose());

  // A second update must accumulate native ray counts, not thresholded cells.
  for (size_t n : {3, 6}) {
    if (!grid.reusable(w, h, origin, poses)) throw std::runtime_error("lost appendable prefix");
    for (size_t i = grid.size(); i < n; ++i) grid.append(*scans[i], poses[i]);
    grid.Update();
  }
  std::unique_ptr<OccupancyGrid> reference(OccupancyGrid::CreateFromScans(scans, .05, 2, .1));
  const auto *data = reference->GetDataPointer();
  if (!std::equal(data, data + reference->GetDataSize(), grid.GetDataPointer()))
    throw std::runtime_error("incremental grid differs from full Karto grid");
  if (grid.reusable(w+1, h, origin, poses) ||
      grid.reusable(w, h, origin + ScanGrid::Point(.001, 0.), poses))
    throw std::runtime_error("grid geometry changed");
  poses[1].SetHeading(.001);
  if (grid.reusable(w, h, origin, poses)) throw std::runtime_error("old pose changed on closure");
}
