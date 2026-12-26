#pragma once

#include "trajectory.hpp"

#include <cstdint>

namespace r4_mvp {

// Keyboard motion selection. Hold is handled at a shared half-cycle boundary;
// it is intentionally not a moving trajectory.
enum class MotionMode { Hold, Forward, Backward, TurnLeft, TurnRight };

const char *motion_mode_name(MotionMode mode);

struct TeleopSample {
  ReferenceSample reference;
  MotionMode mode = MotionMode::Hold;
  std::uint64_t half_index = 0;
  double phase_time_s = 0.0;
};

// Converts the admitted forward gait into differential-stride
// forward/left/right half-cycle templates. A turn reverses the stride on the
// inside pair while keeping the outside pair at the admitted forward stride.
// transition_sample() bridges from the preceding mode with stationary C2
// endpoints, so keyboard changes can be latched without a reference jump.
// turn_intensity normally lies in [0,1]. A bounded negative value is reserved
// for the R4-1 terminal braking half-cycle after yaw feedback predicts
// coast-through at the next stationary boundary.
// This is still an unvalidated logical-joint reference, not a motor driver.
class TeleopPlanner {
  Planner forward_;
  BackwardPlanner backward_;

public:
  TeleopPlanner();

  double half_period_s() const;
  double command_interval_s() const;
  Axes boundary(std::uint64_t half_index,
                MotionMode mode = MotionMode::Forward,
                double turn_intensity = 1.0) const;
  TeleopSample sample(std::uint64_t half_index, double phase_time_s,
                      double logical_time_s, MotionMode mode,
                      double turn_intensity = 1.0) const;
  TeleopSample transition_sample(const Axes &start_boundary,
                                 std::uint64_t half_index,
                                 double phase_time_s,
                                 double logical_time_s,
                                 MotionMode mode,
                                 double turn_intensity = 1.0) const;
  TeleopSample transition_to_home(const Axes &start_boundary,
                                  double phase_time_s,
                                  double logical_time_s) const;
};

} // namespace r4_mvp
