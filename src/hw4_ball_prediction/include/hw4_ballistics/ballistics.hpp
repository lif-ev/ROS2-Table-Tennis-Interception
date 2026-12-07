#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <geometry_msgs/msg/point.hpp>

namespace hw4_ballistics {
using Point = geometry_msgs::msg::Point;
using Vector = std::array<double, 3>;

constexpr double gravity = 9.81;
constexpr double table_z = 0.76;
constexpr double touch_z = table_z + 0.02;
constexpr double half_x = 1.37;
constexpr double half_y = 0.7625;
constexpr double ns_per_s = 1e9;

inline double seconds(int64_t ns) { return static_cast<double>(ns) / ns_per_s; }
inline int64_t nanoseconds(double s) { return std::llround(s * ns_per_s); }

struct Sample {
  int64_t stamp;
  Vector xyz;
};

struct Fit {
  // Position and velocity at the newest observation, which is t = 0.
  Vector origin{};
  Vector velocity{};
  double rmse{};

  Point at(double t) const {
    Point p;
    p.x = origin[0] + velocity[0] * t;
    p.y = origin[1] + velocity[1] * t;
    p.z = origin[2] + velocity[2] * t - 0.5 * gravity * t * t;
    return p;
  }
};

inline Vector compensated(const Sample &sample, double t) {
  return {sample.xyz[0], sample.xyz[1], sample.xyz[2] + 0.5 * gravity * t * t};
}

// Center the time column, then solve the three straight-line regressions with
// centered sums. The slope denominator is the sum of squared time deviations.
inline Fit fit_ballistic(const std::deque<Sample> &samples) {
  const int64_t newest = samples.back().stamp;
  const double count = static_cast<double>(samples.size());
  double mean_t = 0;
  Vector mean{};
  for (const Sample &sample : samples) {
    const double t = seconds(sample.stamp - newest);
    const Vector p = compensated(sample, t);
    mean_t += t / count;
    for (size_t axis = 0; axis < 3; ++axis) mean[axis] += p[axis] / count;
  }
  Fit fit;
  double variance = 0;
  for (const Sample &sample : samples) {
    const double t = seconds(sample.stamp - newest);
    const double dt = t - mean_t;
    const Vector p = compensated(sample, t);
    variance += dt * dt;
    for (size_t axis = 0; axis < 3; ++axis) fit.velocity[axis] += dt * (p[axis] - mean[axis]);
  }
  for (size_t axis = 0; axis < 3; ++axis) {
    fit.velocity[axis] /= variance;
    fit.origin[axis] = mean[axis] - fit.velocity[axis] * mean_t;
  }
  double sum_squares = 0;
  for (const Sample &sample : samples) {
    const Point p = fit.at(seconds(sample.stamp - newest));
    const Vector residual{p.x - sample.xyz[0], p.y - sample.xyz[1], p.z - sample.xyz[2]};
    for (double e : residual) sum_squares += e * e;
  }
  fit.rmse = std::sqrt(sum_squares / count);
  return fit;
}

}  // namespace hw4_ballistics
