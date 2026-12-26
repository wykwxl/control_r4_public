#pragma once

#include "study_plan.hpp"

// Trajectory-only snapshot of Backward V1. It exchanges the horizontal
// endpoint roles while preserving lift/swing/lower timing and coupling.
inline void backward_ensure(bool ok, const std::string &why) {
  angle_v18::require(ok, why);
}

struct BackwardPlan : StudyPlan {
  BackwardPlan(const std::vector<angle_v18::Target> &startup,
               const std::vector<angle_v18::Target> &steady, int count,
               const angle_v1::Limits &limits,
               const angle_v18::Candidate &profile, bool first_only = false,
               double alpha3 = .9, double alpha4 = 1)
      : StudyPlan(startup, steady, count, limits, profile, first_only, alpha3,
                  alpha4) {
    angle_v1::Joints previous{};
    for (auto &channel : channels) {
      if (channel.axis % 4 != 0 && channel.axis % 4 != 2)
        continue;
      backward_ensure(channel.kind == "ADVANCE_AND_SUPPORT",
                      "UNEXPECTED_HORIZONTAL_CHANNEL");
      const int leg = int(channel.axis / 4);
      const double side = (leg == 0 || leg == 2) ? 1.0 : -1.0;
      const bool swing = (leg == 0 || leg == 3) == (channel.half == 0);
      const double logical_goal_deg = swing ? -3.0 : 40.0;
      const double goal = angle_v1::rad(
          (channel.axis % 4 == 0 ? -side : .9 * side) * logical_goal_deg);
      channel = angle_v18::Channel(
          channel.axis, channel.cycle, channel.half, channel.kind,
          channel.begin, channel.duration, previous[channel.axis], goal,
          limits);
      previous[channel.axis] = goal;
    }
    for (auto &segment : segments) {
      segment.start = sample_side(segment.begin, false).q;
      segment.target.q = sample_side(segment.end, true).q;
    }
    for (auto &cycle : cycles) {
      cycle.start_ref = sample_side(cycle.begin, false).q;
      cycle.end_ref = sample_side(cycle.end, true).q;
    }
    for (std::size_t i = 1; i < cycles.size(); ++i)
      backward_ensure(cycles[i].start_ref == cycles[i - 1].end_ref &&
                          cycles[i].start_ref == cycles[i].end_ref,
                      "BACKWARD_ORBIT_NOT_CLOSED");
  }
};
