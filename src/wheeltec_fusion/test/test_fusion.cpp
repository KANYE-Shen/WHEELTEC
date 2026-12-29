#include <gtest/gtest.h>
#include "fusion.hpp"
#include "stationary_imu.hpp"
using namespace wheeltec_fusion;

namespace {
using Twist = geometry_msgs::msg::Twist;
using Imu = sensor_msgs::msg::Imu;

Imu sample(double yaw, double wz = -.004) {
  Imu msg;
  msg.header.frame_id = "gyro_link";
  msg.header.stamp.sec = 324;
  msg.header.stamp.nanosec = 789;
  tf2::Quaternion q;
  q.setRPY(.12, -.07, yaw);
  msg.orientation = tf2::toMsg(q);
  msg.angular_velocity.x = -.002;
  msg.angular_velocity.z = wz;
  msg.orientation_covariance[8] = 1e-6;
  msg.angular_velocity_covariance[8] = 1e-6;
  return msg;
}

Imu parked(StationaryImu &filter, int i, double yaw) {
  const double t = 1. + i * .05;
  filter.wheel(t - .002, Twist{});
  auto msg = sample(yaw);
  filter.correct(t, msg);
  return msg;
}
} // namespace

TEST(StationaryImu, StopsParkedDriftAcrossWrapAndResumesFromHeldHeading) {
  StationaryImu filter;
  const double start = -M_PI + .03;
  Imu held;
  for (int i = 0; i <= 600; ++i) {
    held = parked(filter, i, start - .0002*i);
    EXPECT_DOUBLE_EQ(held.angular_velocity.z, i < 10 ? -.004 : 0.);
  }
  const double anchor = tf2::getYaw(held.orientation);
  EXPECT_NEAR(anchor, start - 9*.0002, 1e-10);
  tf2::Quaternion q;
  tf2::fromMsg(held.orientation, q);
  double roll, pitch, yaw;
  tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
  EXPECT_NEAR(roll, .12, 1e-12);
  EXPECT_NEAR(pitch, -.07, 1e-12);
  EXPECT_EQ(held.header, sample(0).header);
  EXPECT_EQ(held.orientation_covariance, sample(0).orientation_covariance);
  EXPECT_EQ(held.angular_velocity_covariance, sample(0).angular_velocity_covariance);
  EXPECT_DOUBLE_EQ(held.angular_velocity.x, -.002);

  Twist wheels;
  wheels.angular.z = .006;  // Slow in-place rotation, wheel rate differs from gyro.
  filter.wheel(31.049, wheels);
  auto moving = sample(start - .12 + .00025, .005);
  filter.correct(31.05, moving);
  EXPECT_NEAR(tf2::getYaw(moving.orientation), anchor + .00025, 1e-10);
  EXPECT_DOUBLE_EQ(moving.angular_velocity.z, .005);
}

TEST(StationaryImu, ReleasesForMotionAndStaleOrDisorderedMeasurements) {
  StationaryImu parked_filter;
  for (int i = 0; i <= 20; ++i)
    parked(parked_filter, i, -.0002*i);
  const auto check = [&](double wheel_stamp, double imu_stamp, double vx, double wz) {
    auto filter = parked_filter;
    Twist wheels;
    wheels.linear.x = vx;
    if (wheel_stamp > 0)
      filter.wheel(wheel_stamp, wheels);
    auto msg = sample(-.004 + wz*.05, wz);
    filter.correct(imu_stamp, msg);
    EXPECT_DOUBLE_EQ(msg.angular_velocity.z, wz);
    EXPECT_NEAR(tf2::getYaw(msg.orientation), -.0018 + wz*.05, 1e-10);
  };
  check(2.049, 2.05, -.01, -.004);  // Reverse.
  check(2.049, 2.05, 0., .05);      // External rotation, wheels still.
  check(0., 2.05, 0., -.004);       // Missing wheel packet.
  check(0., 2.01, 0., -.004);       // Don't reuse the previous wheel during a burst.
  check(2.1, 2.05, 0., -.004);      // Future wheel packet.
  check(1.997, 2.01, 0., -.004);    // Wheel time regressed.
  check(1.999, 2., 0., -.004);      // Duplicate IMU time.
  check(2.349, 2.35, 0., -.004);    // Both resumed after a capture gap.
}

TEST(Ground, RejectsTiltedFloorWithOutliers) {
  for (float tilt : {1.5f, 3.f}) {
    std::vector<Point> samples;
    float slope = std::tan(tilt * CV_PI / 180);
    for (int i = 6; i < 26; ++i)
      for (int j = -9; j <= 9; ++j)
        samples.emplace_back(i * .1f, j * .1f, slope * (i * .1f - .107f) + (j % 5 == 0 ? .08f : 0));
    Plane plane;
    ASSERT_TRUE(plane.fit(samples, 5));
    EXPECT_NEAR(plane.pitch(), tilt, .05);
    for (auto p : samples)
      if (std::abs(p.z - slope * (p.x - .107f)) < .01)
        EXPECT_LT(std::abs(plane.height(p)), .038);
  }
}

TEST(Features, LegClutterAndNoise) {
  cv::Mat1f h(24, 32, 0.f), z(24, 32, 1.f);
  for (int i = 0; i < 16; ++i)
    h(i, 4) = .48f - .01f * i;
  h(cv::Rect(14, 8, 3, 2)) = .07f;
  cv::RNG rng(123);
  for (int i = 0; i < 12; ++i)
    h(i * 2, rng.uniform(20, 31)) = .09f;
  auto mask = Features{}.extract(h, z);
  EXPECT_EQ(cv::countNonZero(mask), 22);
  EXPECT_TRUE(mask(0, 4));
  EXPECT_TRUE(mask(9, 15));
}

TEST(Mask, KeepsBackgroundAndRawScan) {
  Person box{1, 0, 3, 0, 1.f, -.1f, .1f, .45f, 1.75f};
  uint16_t pixels[] = {1000, 1000, 400, 1900, 1000};
  cv::Mat1w image(1, 5, pixels);
  box.erase(image);
  EXPECT_EQ(pixels[0], 1000);
  EXPECT_EQ(pixels[1], 0);
  EXPECT_EQ(pixels[2], 400);
  EXPECT_EQ(pixels[3], 1900);
  std::vector<float> raw{1, 1, 1, 1, 1, 3, 3, 3, 1, 1, 1};
  auto filtered = filterScan(raw, -.2, .05, .22, 7, {box});
  EXPECT_TRUE(std::isnan(filtered[4]));
  EXPECT_EQ(raw[4], 1);
  EXPECT_EQ(filtered[0], 1);
  EXPECT_EQ(filtered[5], 3);
}

TEST(Mask, RequiresTwoFiniteNeighborsForNoiseFiltering) {
  auto middle = [](float left, float center, float right) {
    return filterScan({left, center, right}, 0, 2 * CV_PI / 540, .22, 7, {})[1];
  };
  for (float missing : {NAN, INFINITY}) {
    EXPECT_EQ(middle(missing, 1.f, 2.f), 1.f);
    EXPECT_EQ(middle(2.f, 1.f, missing), 1.f);
    EXPECT_EQ(middle(1.f, 1.15f, missing), 1.15f);
    EXPECT_EQ(middle(missing, 1.15f, 1.f), 1.15f);
  }
  EXPECT_TRUE(std::isnan(middle(2.f, 1.f, 2.f)));    // Isolated spike.
  EXPECT_TRUE(std::isnan(middle(1.f, 1.15f, 2.f))); // Grazing shadow, only one large jump.
  Person box{0, 0, 0, 0, 1.f, -.1f, .1f, .45f, 1.75f};
  EXPECT_TRUE(std::isnan(filterScan({NAN, 1.f, INFINITY}, 0, .01, .22, 7, {box})[1]));
}

TEST(Fusion, AsymmetricEvidence) {
  Evidence e;
  e.hit(1, 4);
  e.hit(1, 4);
  EXPECT_EQ(e.fuse(0, false, 8, 2, 4), 0);
  e.hit(2, 4);
  EXPECT_EQ(e.fuse(0, false, 8, 2, 4), 100);
  EXPECT_EQ(e.fuse(-1, false, 8, 2, 4), 100);
  for (int i = 3; i <= 6; i++)
    e.clear(i);
  EXPECT_EQ(e.fuse(0, false, 0, 2, 4), 0);
  // A lone noisy return must not resurrect a previously cleared obstacle.
  e.hit(7, 4);
  e.hit(7, 4);
  EXPECT_EQ(e.fuse(0, false, 0, 2, 4), 0);
  e.hit(8, 4);
  EXPECT_EQ(e.fuse(0, false, 0, 2, 4), 100);
  Evidence ghost;
  EXPECT_EQ(ghost.fuse(100, false, 3, 2, 4), 100);
  EXPECT_EQ(ghost.fuse(100, false, 4, 2, 4), 0);
  ghost.clear(1);
  ghost.clear(1);
  ghost.clear(2);
  EXPECT_EQ(ghost.fuse(100, true, 0, 2, 4), 0);
  EXPECT_EQ(ghost.fuse(100, false, 0, 2, 4), 100);
}

TEST(Fusion, PreservesPassesAcrossShiftAndExpansion) {
  const std::vector<int> old{1, 0, 3, 0, 4, 0};
  const Pose old_origin{1., 2., 0}, new_origin{.5, 1.75, 0};
  auto passes = remapPasses(old, 3, .25, {6, 4}, .25, new_origin.inverse() * old_origin);
  std::vector<int> expected(24);
  expected[1 * 6 + 2] = 1;
  expected[1 * 6 + 4] = 3;
  expected[2 * 6 + 3] = 4;
  EXPECT_EQ(passes, expected);
}

TEST(Fusion, RemapsCellCentersAndKeepsMaximumOnCollision) {
  // Centers at -0.125, 0.125, 0.375, 0.625 and 0.875 m after the shift.
  auto passes = remapPasses({4, 3, 1, 2, 4}, 5, .25, {2, 1}, .5, {-.25, 0, 0});
  EXPECT_EQ(passes, (std::vector<int>{3, 4}));
  auto finer = remapPasses({3, 2}, 2, .5, {4, 2}, .25, {});
  EXPECT_EQ(finer, (std::vector<int>{0, 0, 0, 0, 0, 3, 0, 2}));
}

TEST(Fusion, ThinReturnsRequireDistinctViewsAndRejectBroadSurfaces) {
  EXPECT_TRUE(thinReturn({4, 4, 2, 4, 4}, 2));
  EXPECT_TRUE(thinReturn({4, 2, 2, 4, 4}, 2));
  EXPECT_FALSE(thinReturn({4, 2, 2, 2, 2}, 2));
  EXPECT_FALSE(thinReturn({NAN, 2, 2, 4, 4}, 2));
  Parallax evidence;
  for (int i = 1; i <= 6; ++i)
    evidence.observe(i, {});
  EXPECT_FALSE(evidence.confirmed());
  evidence.observe(7, {.25, 0, 0});
  EXPECT_TRUE(evidence.confirmed());
  Parallax noise;
  for (int i = 0; i < 8; ++i)
    noise.observe(1, {.2*i, 0, 0});
  EXPECT_FALSE(noise.confirmed());
}
