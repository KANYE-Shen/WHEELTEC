#include <gtest/gtest.h>
#include "fusion.hpp"
using namespace wheeltec_fusion;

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
