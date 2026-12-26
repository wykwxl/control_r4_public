#pragma once
namespace v2_design {
constexpr double shape_alpha=1.0,j4_delay=0.0;
constexpr double time_scale=20.0/23.0;
constexpr double half_period=4.0,period=8.0;
constexpr double lift=44.0/23.0,lower=44.0/23.0;
constexpr double advance_begin=27.0/23.0,travel=34.0/23.0;
constexpr double lower_end=88.0/23.0,hold=4.0/23.0;
// Archived SIM_ONLY reference planning gates, not certified hardware limits.
constexpr bool historical_planning_limits_enabled=false;
}
