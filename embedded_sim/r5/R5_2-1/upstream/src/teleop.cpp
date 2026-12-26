#include "r4_position/teleop.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace r4_mvp {
namespace {

// Reversing most of the inside stride gives an approximately in-place turn in
// the R4-1 model. The yaw loop can continuously blend this differential stride
// and briefly reverse it for a bounded terminal braking half-cycle.
constexpr double kLeftInnerStrideScale = -0.85;
constexpr double kRightInnerStrideScale = -0.80;

void require(bool condition, const char *message) {
  if (!condition)
    throw std::invalid_argument(message);
}

struct Blend {
  double q;
  double dq;
  double ddq;
  double jerk;
};

Blend quintic(double phase, double duration) {
  const double u = std::clamp(phase / duration, 0.0, 1.0);
  const double u2 = u * u;
  const double u3 = u2 * u;
  const double u4 = u3 * u;
  const double u5 = u4 * u;
  return {
      10.0 * u3 - 15.0 * u4 + 6.0 * u5,
      (30.0 * u2 - 60.0 * u3 + 30.0 * u4) / duration,
      (60.0 * u - 180.0 * u2 + 120.0 * u3) /
          (duration * duration),
      (60.0 - 360.0 * u + 360.0 * u2) /
          (duration * duration * duration)};
}

double mode_factor(MotionMode mode, std::size_t axis,
                   double turn_intensity) {
  const std::size_t joint = axis % 4;
  if (joint != 0 && joint != 2)
    return 1.0;
  const std::size_t leg = axis / 4;
  const bool left = leg == 0 || leg == 2;
  double nominal = 1.0;
  if (mode == MotionMode::TurnLeft)
    nominal = left ? kLeftInnerStrideScale : 1.0;
  else if (mode == MotionMode::TurnRight)
    nominal = left ? 1.0 : kRightInnerStrideScale;
  if (mode == MotionMode::TurnLeft || mode == MotionMode::TurnRight)
    return 1.0 + turn_intensity * (nominal - 1.0);
  return 1.0;
}

double template_start(std::uint64_t half_index) {
  constexpr double half = 3.5;
  if (half_index < 2)
    return 3.0 + half * double(half_index);
  // Cycle two is the admitted steady-cycle template and may be repeated.
  return 10.0 + half * double(half_index % 2);
}

} // namespace

const char *motion_mode_name(MotionMode mode) {
  switch (mode) {
  case MotionMode::Hold: return "hold";
  case MotionMode::Forward: return "forward";
  case MotionMode::Backward: return "backward";
  case MotionMode::TurnLeft: return "left";
  case MotionMode::TurnRight: return "right";
  }
  return "unknown";
}

TeleopPlanner::TeleopPlanner()
    : forward_([] {
        FrozenConfig config;
        config.cycles = 2;
        return config;
      }()), backward_(2) {}

double TeleopPlanner::half_period_s() const {
  return 0.5 * forward_.config().cycle_s;
}

double TeleopPlanner::command_interval_s() const {
  return forward_.config().command_interval_s;
}

Axes TeleopPlanner::boundary(std::uint64_t half_index, MotionMode mode,
                             double turn_intensity) const {
  require(mode != MotionMode::Hold, "HOLD_HAS_NO_MOVING_BOUNDARY");
  require(std::isfinite(turn_intensity) && turn_intensity >= -0.5 &&
              turn_intensity <= 1.0,
          "INVALID_TURN_INTENSITY");
  const double time = template_start(half_index);
  Axes result = mode == MotionMode::Backward
                    ? backward_.sample(time).q_ref
                    : forward_.sample(time).q_ref;
  for (std::size_t axis = 0; axis < axes; ++axis)
    result[axis] *= mode_factor(mode, axis, turn_intensity);
  return result;
}

TeleopSample TeleopPlanner::sample(std::uint64_t half_index,
                                   double phase_time_s,
                                   double logical_time_s,
                                   MotionMode mode,
                                   double turn_intensity) const {
  return transition_sample(boundary(half_index, mode, turn_intensity), half_index,
                           phase_time_s, logical_time_s, mode,
                           turn_intensity);
}

TeleopSample TeleopPlanner::transition_sample(
    const Axes &start_boundary, std::uint64_t half_index,
    double phase_time_s, double logical_time_s, MotionMode mode,
    double turn_intensity) const {
  require(mode != MotionMode::Hold, "HOLD_HAS_NO_MOVING_REFERENCE");
  require(std::isfinite(phase_time_s) && phase_time_s >= 0.0 &&
              phase_time_s <= half_period_s(),
          "INVALID_TELEOP_PHASE_TIME");
  require(std::isfinite(logical_time_s) && logical_time_s >= 0.0,
          "INVALID_TELEOP_LOGICAL_TIME");
  require(std::isfinite(turn_intensity) && turn_intensity >= -0.5 &&
              turn_intensity <= 1.0,
          "INVALID_TURN_INTENSITY");

  std::uint64_t source_half = half_index;
  if (half_index > 0 && mode == MotionMode::Backward) {
    const std::uint64_t alternate_half =
        half_index % 2 == 0 ? half_index - 1 : half_index + 1;
    auto distance = [&](std::uint64_t candidate) {
      const Axes candidate_start = boundary(candidate, mode, turn_intensity);
      double squared = 0.0;
      for (std::size_t axis = 0; axis < axes; ++axis) {
        const double error = candidate_start[axis] - start_boundary[axis];
        squared += error * error;
      }
      return squared;
    };
    if (distance(alternate_half) < 1e-20 &&
        distance(alternate_half) < distance(source_half))
      source_half = alternate_half;
  }
  const double start_time = template_start(source_half);
  const double end_time = start_time + half_period_s();
  const bool backward = mode == MotionMode::Backward;
  const auto start = backward ? backward_.sample(start_time)
                              : forward_.sample(start_time);
  const auto end = backward ? backward_.sample(end_time)
                            : forward_.sample(end_time);
  const auto source = backward ? backward_.sample(start_time + phase_time_s)
                               : forward_.sample(start_time + phase_time_s);
  const Axes target_boundary =
      boundary(source_half + 1, mode, turn_intensity);
  const Blend blend = quintic(phase_time_s, half_period_s());

  TeleopSample output;
  output.reference = source;
  output.reference.time_s = logical_time_s;
  output.reference.cycle_index = unsigned(half_index / 2 + 1);
  output.reference.cycle_kind = half_index < 2 ? "teleop_startup" : "teleop_steady";
  output.reference.phase = std::string("TELEOP_") + motion_mode_name(mode) +
                           "/" + source.phase;
  output.reference.channel_state += std::string("; TELEOP MODE ") +
                                    motion_mode_name(mode);
  output.reference.reference_complete = false;
  output.reference.home_reference_only = false;
  output.mode = mode;
  output.half_index = source_half;
  output.phase_time_s = phase_time_s;

  for (std::size_t axis = 0; axis < axes; ++axis) {
    require(std::isfinite(start_boundary[axis]),
            "NONFINITE_TELEOP_START_BOUNDARY");
    const double forward_delta = end.q_ref[axis] - start.q_ref[axis];
    const double requested_delta =
        target_boundary[axis] - start_boundary[axis];
    const double forward_bridge_q =
        start.q_ref[axis] + blend.q * forward_delta;
    const double forward_bridge_dq = blend.dq * forward_delta;
    const double forward_bridge_ddq = blend.ddq * forward_delta;
    const double forward_bridge_jerk = blend.jerk * forward_delta;
    const double requested_bridge_q =
        start_boundary[axis] + blend.q * requested_delta;
    const double requested_bridge_dq = blend.dq * requested_delta;
    const double requested_bridge_ddq = blend.ddq * requested_delta;
    const double requested_bridge_jerk = blend.jerk * requested_delta;
    const double factor = mode_factor(mode, axis, turn_intensity);
    output.reference.q_ref[axis] =
        requested_bridge_q + factor *
            (source.q_ref[axis] - forward_bridge_q);
    output.reference.dq_ref[axis] =
        requested_bridge_dq + factor *
            (source.dq_ref[axis] - forward_bridge_dq);
    output.reference.ddq_ref[axis] =
        requested_bridge_ddq + factor *
            (source.ddq_ref[axis] - forward_bridge_ddq);
    output.reference.jerk_ref[axis] =
        requested_bridge_jerk + factor *
            (source.jerk_ref[axis] - forward_bridge_jerk);

    const auto &joint = logical_joints()[axis];
    require(std::isfinite(output.reference.q_ref[axis]) &&
                std::isfinite(output.reference.dq_ref[axis]) &&
                std::isfinite(output.reference.ddq_ref[axis]) &&
                std::isfinite(output.reference.jerk_ref[axis]),
            "NONFINITE_TELEOP_REFERENCE");
    require(output.reference.q_ref[axis] >= joint.minimum_rad &&
                output.reference.q_ref[axis] <= joint.maximum_rad,
            "TELEOP_POSITION_LIMIT");
  }
  output.reference.valid = output.reference.q_valid =
      output.reference.dq_valid = output.reference.ddq_valid = true;
  return output;
}

TeleopSample TeleopPlanner::transition_to_home(
    const Axes &start_boundary, double phase_time_s,
    double logical_time_s) const {
  require(std::isfinite(phase_time_s) && phase_time_s >= 0.0 &&
              phase_time_s <= half_period_s(),
          "INVALID_HOME_TRANSITION_PHASE_TIME");
  require(std::isfinite(logical_time_s) && logical_time_s >= 0.0,
          "INVALID_HOME_TRANSITION_LOGICAL_TIME");
  const Blend blend = quintic(phase_time_s, half_period_s());
  TeleopSample output;
  output.mode = MotionMode::Hold;
  output.phase_time_s = phase_time_s;
  output.reference.time_s = logical_time_s;
  output.reference.phase = "TELEOP_RECENTER_HOME";
  output.reference.cycle_kind = "direction_change_transition";
  output.reference.scheduled_group = "NONE";
  output.reference.channel_state =
      "ALL AXES C2 RECENTER; J4 HOME HOLD";
  for (std::size_t axis = 0; axis < axes; ++axis) {
    require(std::isfinite(start_boundary[axis]),
            "NONFINITE_HOME_TRANSITION_START");
    output.reference.q_ref[axis] = (1.0 - blend.q) * start_boundary[axis];
    output.reference.dq_ref[axis] = -blend.dq * start_boundary[axis];
    output.reference.ddq_ref[axis] = -blend.ddq * start_boundary[axis];
    output.reference.jerk_ref[axis] = -blend.jerk * start_boundary[axis];
    const auto &joint = logical_joints()[axis];
    require(output.reference.q_ref[axis] >= joint.minimum_rad &&
                output.reference.q_ref[axis] <= joint.maximum_rad,
            "HOME_TRANSITION_POSITION_LIMIT");
  }
  output.reference.valid = output.reference.q_valid =
      output.reference.dq_valid = output.reference.ddq_valid = true;
  return output;
}

} // namespace r4_mvp
