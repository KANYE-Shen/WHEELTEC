#pragma once
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <vector>

namespace wheeltec_fusion {
using Point = cv::Point3f;
struct Plane {
  Point n{0, 0, 1};
  float d = 0;
  bool valid = false;
  float height(Point p) const { return n.dot(p) + d; }
  float pitch() const { return std::atan2(-n.x, n.z) * 180 / CV_PI; }

  bool fit(const std::vector<Point> &points, float limit) {
    int count = points.size(), best = 0;
    if (count < 24)
      return false;
    cv::RNG random(23);
    float min_z = std::cos(limit * CV_PI / 180);
    Plane candidate;
    for (int i = 0; i < 40; ++i) {
      auto sample = [&] { return points[random.uniform(0, count)]; };
      auto a = sample(), b = sample(), c = sample();
      auto normal = (b - a).cross(c - a);
      if (std::abs(normal.z) < .002)
        continue;
      normal *= std::copysign(1. / cv::norm(normal), normal.z);
      float offset = -normal.dot(a);
      if (normal.z < min_z || std::abs(offset) > .05)
        continue;
      int votes = 0;
      for (auto p : points)
        votes += std::abs(normal.dot(p) + offset) < .012;
      if (votes > best) {
        best = votes;
        candidate = {normal, offset, true};
      }
    }
    if (best < .35 * count)
      return false;
    // Least-squares refinement on the consensus set, z = ax + by + c.
    cv::Matx33d lhs = cv::Matx33d::zeros();
    cv::Vec3d rhs{};
    for (auto p : points)
      if (std::abs(candidate.height(p)) < .012) {
        cv::Vec3d v(p.x, p.y, 1);
        lhs += v * v.t();
        rhs += v * p.z;
      }
    cv::Vec3d abc;
    // When facing a wall, a narrow strip of floor cannot constrain pitch.
    if (lhs(0, 0) - lhs(0, 2) * lhs(0, 2) / best < best * .01)
      return false;
    if (!cv::solve(lhs, rhs, abc, cv::DECOMP_CHOLESKY))
      return false;
    Point normal(-abc[0], -abc[1], 1);
    normal *= 1. / cv::norm(normal);
    float offset = -abc[2] * normal.z;
    if (normal.z < min_z || std::abs(offset) > .05)
      return false;
    float alpha = valid ? .25f : 1.f;
    n += (normal - n) * alpha;
    n *= 1. / cv::norm(n);
    d += alpha * (offset - d);
    valid = true;
    return true;
  }
};

struct Features {
  float min_h = .038, max_h = .60, span = .10, spread = .06, clutter = .25;
  int area = 6;
  cv::Mat1b extract(const cv::Mat1f &h, const cv::Mat1f &z) const {
    cv::Mat1b low, mask(h.size(), uint8_t(0));
    cv::inRange(h, min_h, clutter, low);
    cv::Mat1i labels, stats;
    cv::Mat centers;
    int count = cv::connectedComponentsWithStats(low, labels, stats, centers);
    std::vector<uint8_t> keep(count);
    for (int i = 1; i < count; i++)
      keep[i] = stats(i, cv::CC_STAT_AREA) >= area;
    for (int y = 0; y < h.rows; y++)
      for (int x = 0; x < h.cols; x++)
        mask(y, x) = keep[labels(y, x)];
    for (int x = 0; x < h.cols; x++) {
      int start = -1;
      float hi = 0, lo = 0;
      for (int y = 0; y <= h.rows; y++) {
        bool ok = y < h.rows && h(y, x) >= min_h && h(y, x) <= max_h;
        if (start >= 0 && (!ok || std::abs(z(y, x) - z(start, x)) > spread)) {
          if (hi - lo >= span)
            for (int i = start; i < y; i++)
              mask(i, x) = 1;
          start = -1;
        }
        if (!ok)
          continue;
        if (start < 0) {
          start = y;
          hi = lo = h(y, x);
        }
        hi = std::max(hi, h(y, x));
        lo = std::min(lo, h(y, x));
      }
    }
    return mask;
  }
};

struct Person {
  int left, top, right, bottom;
  float depth, begin, end, near, far;
  void erase(cv::Mat1w &image) const {
    for (int y = std::max(0, top); y <= std::min(image.rows - 1, bottom); y++)
      for (int x = std::max(0, left); x <= std::min(image.cols - 1, right); x++) {
        auto &mm = image(y, x);
        if (mm >= 1000 * near && mm <= 1000 * far)
          mm = 0;
      }
  }
};
inline std::vector<float> filterScan(const std::vector<float> &scan, float start, float step,
                                     float jump, float shadow, const std::vector<Person> &boxes) {
  auto out = scan;
  const float lateral = std::abs(std::sin(step)) / std::tan(shadow * CV_PI / 180);
  const float forward = std::cos(step);
  for (size_t i = 0; i < scan.size(); ++i) {
    float r = scan[i];
    if (!std::isfinite(r))
      continue;
    if (i > 0 && i + 1 < scan.size()) {
      float a = scan[i - 1], b = scan[i + 1];
      if (std::isfinite(a) && std::isfinite(b)) {
        // A grazing return lies between the foreground edge and background.
        if ((std::abs(a - r) > jump && std::abs(b - r) > jump) ||
            (std::min(a, b) * (forward + lateral) < r && std::max(a, b) > r + jump))
          out[i] = NAN;
      }
    }
    for (auto &box : boxes) {
      float angle = std::remainder(start + i * step - box.begin, 2 * CV_PI);
      if (angle >= 0 && angle <= box.end - box.begin && r >= box.near && r <= box.far)
        out[i] = NAN;
    }
  }
  return out;
}

struct Pose {
  double x = 0, y = 0, a = 0;
  cv::Point2d apply(double u, double v) const {
    return {x + u * cos(a) - v * sin(a), y + u * sin(a) + v * cos(a)};
  }
  Pose operator*(Pose p) const {
    auto q = apply(p.x, p.y);
    return {q.x, q.y, a + p.a};
  }
  Pose inverse() const { return {-x * cos(a) - y * sin(a), x * sin(a) - y * cos(a), -a}; }
  double distance(Pose p) const { return hypot(x - p.x, y - p.y); }
};

// new_from_old maps metric coordinates between grids via their world origins.
inline std::vector<int> remapPasses(const std::vector<int> &old, int old_width,
                                    double old_resolution, cv::Size size, double resolution,
                                    Pose new_from_old) {
  std::vector<int> passes(size_t(size.width) * size.height);
  for (size_t i = 0; i < old.size(); ++i) {
    if (!old[i])
      continue;
    auto p = new_from_old.apply((i % old_width + .5) * old_resolution,
                                (i / old_width + .5) * old_resolution);
    int x = cvFloor(p.x / resolution), y = cvFloor(p.y / resolution);
    if (x < 0 || x >= size.width || y < 0 || y >= size.height)
      continue;
    auto &count = passes[size_t(y) * size.width + x];
    count = std::max(count, old[i]);
  }
  return passes;
}

// Narrow foreground silhouettes must have measured background on both sides.
inline bool thinReturn(const std::vector<float> &ranges, size_t i) {
  const float l = ranges[i - 2], r = ranges[i + 2];
  return std::isfinite(l) && std::isfinite(r) && std::min(l, r) > ranges[i] + .18f;
}

struct Parallax {
  int last = 0, votes = 0;
  cv::Point2f first;
  bool moved = false;
  void observe(int frame, Pose p) {
    if (last == frame)
      return;
    if (!votes)
      first = cv::Point2f(p.x, p.y);
    moved |= std::hypot(first.x - p.x, first.y - p.y) >= .18;
    last = frame;
    ++votes;
  }
  bool confirmed() const { return moved && votes >= 4; }
};

struct Evidence {
  int hits = 0, free = 0, last_hit = 0, last_free = 0;
  void hit(int frame, int carve) {
    // Once cleared, a new obstacle needs independent confirmation again.
    if (free >= carve)
      hits = 0;
    if (last_hit != frame)
      ++hits;
    last_hit = frame;
    free = 0;
  }
  void clear(int frame) {
    if (frame != last_hit && frame != last_free)
      ++free;
    last_free = frame;
  }
  int fuse(int raw, bool isolated, int passes, int confirm, int carve) const {
    if (hits >= confirm && free < carve)
      return 100;
    if (raw >= 50 && (passes >= carve || (isolated && !hits && free >= 2)))
      return 0;
    return raw;
  }
};
} // namespace wheeltec_fusion
