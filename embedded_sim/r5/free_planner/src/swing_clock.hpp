// 功能与用途：仅前进空中摆腿的平滑时间重分配；不改变几何轨迹或落地等待。
#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace r5_swing {
// Saving is a fraction of nominal swing time, NOT a motor velocity command.
// t(u) is C2 and strictly increasing for the admitted 0..8% range. Outside
// the middle window dt/du equals the original cycle, retaining the initial
// lift and final descent timing. The body and foot use the same inverse.
struct Clock {
  double cycle;
  double saving;
  static constexpr double begin = .18;
  static constexpr double end = .85;
  static bool validSaving(double value) {
    return std::isfinite(value) && value >= 0 && value <= .08;
  }
  Clock(double nominal, double fraction) : cycle(nominal), saving(fraction) {
    if (!std::isfinite(cycle) || cycle <= 0 || !validSaving(saving))
      throw std::runtime_error("invalid forward swing clock (saving must be 0..0.08)");
  }
  double timeAt(double progress) const {
    const double u = std::clamp(progress, 0., 1.);
    if (saving == 0) return cycle * u;
    const double x = std::clamp((u - begin) / (end - begin), 0., 1.);
    const double blend = x*x*x*(10 + x*(-15 + 6*x));
    return cycle * (u - saving * blend);
  }
  double progressAt(double elapsed) const {
    if (saving == 0) return std::clamp(elapsed / cycle, 0., 1.);
    if (elapsed <= timeAt(begin)) return std::clamp(elapsed / cycle, 0., begin);
    if (elapsed >= timeAt(end)) return std::clamp(elapsed / cycle + saving, end, 1.);
    double low = begin, high = end;
    for (int i = 0; i < 42; ++i) {
      const double middle = .5 * (low + high);
      if (timeAt(middle) < elapsed) low = middle;
      else high = middle;
    }
    return .5 * (low + high);
  }
};
} // namespace r5_swing
