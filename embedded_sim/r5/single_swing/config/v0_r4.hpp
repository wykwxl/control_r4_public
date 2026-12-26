#pragma once

namespace v0_r4 {

// R5_1 derived lift-70 profile.  The frozen imported source remains under
// upstream/; this header is selected only by the integrated R5_1 target.
constexpr double startup_time = 2.50;
constexpr double settle_time = 0.50;
constexpr double body_drop = 0.020;
constexpr double step_length = 0.140;
constexpr double turn_angle = 5.0 * 0.017453292519943295;

// The 185 mm sole reference reaches J2/J6/J10/J14=69.5 deg: the 70 deg
// model range with its existing 0.5 deg IK guard.  The longer swing and lower
// reference-speed cap provide 0.49--0.76 s near the peak in the four-leg
// export so real joints are not asked to follow the old 1.25 s transient.
constexpr double swing_clearance = 0.185;
constexpr double cycle_time = 3.25;
constexpr double body_shift_time = 1.20;
constexpr double body_shift_settle_time = 0.20;
constexpr double touchdown_min_time = 0.08;
constexpr double touchdown_max_time = 0.55;
constexpr double touchdown_force_threshold = 5.0;
constexpr double touchdown_confirm_time = 0.04;
constexpr double lift_fraction = 0.18;
constexpr double travel_fraction = 0.52;
constexpr double lower_fraction = 0.30;

constexpr double max_body_support_shift_x = 0.0;
constexpr double max_body_support_shift_y = 0.015;
constexpr double support_center_margin = 0.020;

constexpr double initial_stance_widening = 0.017;
constexpr double swing_lateral_retraction = 0.10;
constexpr double base_feedback_gain = 0.8;
constexpr double base_feedback_limit = 0.050;
constexpr double attitude_feedback_gain = 0.8;
constexpr double attitude_feedback_limit = 0.10;
constexpr double heading_integral_gain = 0.0;
constexpr double heading_integral_limit = 0.10;
constexpr double feedback_time_constant = 0.20;
constexpr double ik_position_weight = 100.0;
constexpr double ik_normal_weight = 80.0;
constexpr double ik_swing_j4_weight = 100.0;
constexpr double swing_j4_blend_fraction = 0.30;
constexpr double swing_j4_adjustment = 8.0 * 0.017453292519943295;
constexpr double swing_gravity_gain = 0.5;
constexpr double gravity_torque_limit = 2.0;
constexpr double gravity_torque_rate = 4.0;
constexpr double collision_margin = 0.001;
constexpr double swing_travel_start = 0.15;
constexpr double swing_travel_end = 0.85;
constexpr double max_swing_body_excursion = 0.010;
constexpr double ik_lateral_weight = 0.20;
constexpr double minimum_visual_ground_clearance = -0.003;

constexpr double preferred_j1 = 0.0;
constexpr double preferred_j2 = 20.0 * 0.017453292519943295;
constexpr double preferred_j3 = 0.0;
constexpr double preferred_j4 = -20.0 * 0.017453292519943295;
constexpr double posture_weight = 0.10;
constexpr double ik_damping = 1.0e-4;
constexpr double ik_max_step = 0.035;

constexpr double joint_kp = 135.0;
constexpr double joint_kd = 3.0;
constexpr double max_reference_speed = 80.0 * 0.017453292519943295;

} // namespace v0_r4
