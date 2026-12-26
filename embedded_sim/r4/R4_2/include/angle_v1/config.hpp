#pragma once
#include "quintic.hpp"
#include <array>

namespace angle_v1::config {
constexpr double kp = 120.0, kd = 2.5;
constexpr double hold_duration = 3.0;
constexpr double move_duration = 2.0, target_hold = 0.5, final_hold = 1.0;
// Retained as historical metadata only; not V2.3 rejection conditions.
constexpr double historical_vmax = rad(30), historical_amax = rad(50);
// Fixed SIM_ONLY observation/acceptance criteria, specified before running A.
constexpr double severe_tilt = rad(12), severe_base_height = 0.08;
constexpr double max_penetration = 0.005;
constexpr double unexpected_contact_force = 1.0;
constexpr double support_force = 1.0, slip_load = 5.0;
constexpr double slip_speed = 0.02, slip_confirm = 0.05;
constexpr double sustained_saturation = 0.05;
constexpr double a_max_drop = 0.030, a_max_tilt = rad(5);
constexpr double a_max_error = rad(5), a_settled_rms_error = rad(2);
constexpr double settled_window = 0.5, a_settled_max_speed = rad(5);
constexpr double a_min_loaded_fraction = 0.95, a_max_loaded_excursion = 0.010;
constexpr double b_max_error = rad(5), b_final_error = rad(2);
constexpr double b_max_drop = 0.030, b_max_tilt = rad(5);
inline constexpr std::array<const char*, 4> legs = {
    "front_left", "front_right", "rear_left", "rear_right"};
inline constexpr const char* formal_model_sha =
    "3F7D77810C166FEDB41B00929548EC3BE1EA3F4D7218B3C9ED735A91FA57FA3D";
}  // namespace angle_v1::config
