#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>

namespace angle_v1 {
constexpr std::size_t axes = 16;
constexpr double pi = 3.14159265358979323846;
constexpr double rad(double degrees) { return degrees * pi / 180.0; }
using Joints = std::array<double, axes>;
struct Limits { Joints minimum{}, maximum{}, velocity{}, acceleration{}; };
enum class DurationPolicy { Strict, Stretch };
struct Reference { Joints q{}, dq{}, ddq{}; bool complete = false; };

// Independent C++17 implementation of trajectory_v1/src/Quintic.cs mathematics.
// No model, foot position, or control dependencies. Dimension fixed by the type.
class Quintic {
 public:
  Quintic(const Joints& start, const Joints& goal, const Limits& limits,
          double requested, DurationPolicy policy, double floor = 0.01, double ceiling = 60.0)
      : start_(start), goal_(goal) {
    require(std::isfinite(requested) && requested > 0, "INVALID_DURATION");
    require(std::isfinite(floor) && std::isfinite(ceiling) && floor > 0 && ceiling >= floor,
            "INVALID_TIME_BUDGET");
    require(policy == DurationPolicy::Strict || policy == DurationPolicy::Stretch, "INVALID_POLICY");
    required_ = floor;
    for (std::size_t i = 0; i < axes; ++i) {
      require(std::isfinite(start[i]) && std::isfinite(goal[i]) &&
              std::isfinite(limits.minimum[i]) && std::isfinite(limits.maximum[i]) &&
              std::isfinite(limits.velocity[i]) && std::isfinite(limits.acceleration[i]), "NONFINITE");
      require(limits.minimum[i] <= limits.maximum[i] && limits.velocity[i] > 0 &&
              limits.acceleration[i] > 0, "INVALID_LIMIT");
      require(start[i] >= limits.minimum[i] && start[i] <= limits.maximum[i] &&
              goal[i] >= limits.minimum[i] && goal[i] <= limits.maximum[i], "POSITION_LIMIT");
      delta_[i] = goal[i] - start[i];
      require(std::isfinite(delta_[i]), "NONFINITE_DELTA");
      const double distance = std::abs(delta_[i]);
      const double needed = std::max(1.875 * distance / limits.velocity[i],
          std::sqrt((10.0 * std::sqrt(3.0) / 3.0) * distance / limits.acceleration[i]));
      require(std::isfinite(needed), "NONFINITE_DURATION");
      required_ = std::max(required_, needed);
    }
    require(policy != DurationPolicy::Strict || requested >= required_, "DURATION_TOO_SHORT");
    duration_ = policy == DurationPolicy::Stretch ? std::max(requested, required_) : requested;
    require(std::isfinite(duration_) && duration_ <= ceiling, "TIME_BUDGET_EXCEEDED");
    for (std::size_t i = 0; i < axes; ++i) {
      peak_velocity_[i] = 1.875 * std::abs(delta_[i]) / duration_;
      peak_acceleration_[i] = (10.0 * std::sqrt(3.0) / 3.0) * std::abs(delta_[i]) / duration_ / duration_;
      require(std::isfinite(peak_velocity_[i]) && std::isfinite(peak_acceleration_[i]) &&
              peak_velocity_[i] <= limits.velocity[i] * (1 + 1e-12) &&
              peak_acceleration_[i] <= limits.acceleration[i] * (1 + 1e-12), "ANALYTIC_LIMIT_FAILURE");
    }
  }
  Reference sample(double elapsed) const {
    require(std::isfinite(elapsed) && elapsed >= 0, "INVALID_SAMPLE_TIME");
    Reference r;
    r.complete = elapsed >= duration_;
    if (elapsed == 0 || r.complete) { r.q = r.complete ? goal_ : start_; return r; }
    const double u = elapsed / duration_;
    const double s = u * u * u * (10 + u * (-15 + 6 * u));
    const double ds = 30 * u * u * (1 - u) * (1 - u) / duration_;
    const double dds = 60 * u * (1 - u) * (1 - 2 * u) / duration_ / duration_;
    for (std::size_t i = 0; i < axes; ++i) {
      r.q[i] = start_[i] + delta_[i] * s;
      r.dq[i] = delta_[i] * ds;
      r.ddq[i] = delta_[i] * dds;
      require(std::isfinite(r.q[i]) && std::isfinite(r.dq[i]) && std::isfinite(r.ddq[i]), "NONFINITE_SAMPLE");
    }
    return r;
  }
  double duration() const { return duration_; }
  double required_duration() const { return required_; }
  const Joints& peak_velocity() const { return peak_velocity_; }
  const Joints& peak_acceleration() const { return peak_acceleration_; }
 private:
  static void require(bool okay, const char* message) { if (!okay) throw std::invalid_argument(message); }
  Joints start_{}, goal_{}, delta_{}, peak_velocity_{}, peak_acceleration_{};
  double duration_ = 0, required_ = 0;
};
}  // namespace angle_v1
