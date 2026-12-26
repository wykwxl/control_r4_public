#pragma once
namespace v2_design {
constexpr double shape_alpha=1.0,j4_delay=0.0;
constexpr double relative_time_scale=7.0/8.0;
constexpr double time_scale=(20.0/23.0)*relative_time_scale;
constexpr double half_period=3.5,period=7.0;
constexpr double lift=77.0/46.0,lower=77.0/46.0;
constexpr double advance_begin=189.0/184.0,travel=119.0/92.0;
constexpr double lower_end=77.0/23.0,hold=7.0/46.0;
// Archived metadata stays disabled; all physical-time safety thresholds unchanged.
constexpr bool historical_planning_limits_enabled=false;
}
