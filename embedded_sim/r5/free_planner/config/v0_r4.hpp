#pragma once

namespace v0_r4 {

// Shared free planner settings. The R5_1 fixed chain has its own frozen inputs.
constexpr double startup_time = 2.50;
constexpr double settle_time = 0.50;
constexpr double body_drop = 0.020;
constexpr double step_length = 0.140;
// Only segmented/keyboard forward uses the validated longer stride.
// Backward, turns and the legacy non-segmented entry retain their old geometry.
constexpr double forward_step_length = 0.150;
// A fresh FL-first forward start is already in the IK low stance. The faster
// entry requires observed settling and still runs settle_time in full.
constexpr double forward_startup_hold = 0.50;
constexpr int forward_start_percent[] = {85, 95, 105, 115};
static_assert(forward_start_percent[0] + forward_start_percent[1] +
              forward_start_percent[2] + forward_start_percent[3] == 400);
constexpr double forward_anchor_time = 0.45;
constexpr double forward_marker_time = 0.05;
constexpr double forward_capture_time = 0.05;
constexpr double forward_confirm_time = 0.10;
constexpr double turn_angle = 5.0 * 0.017453292519943295;
// A/D always request a quarter turn. Keep the round size and count coupled.
constexpr int online_turn_rounds = 9; // Existing 10 degree planner
constexpr int classic_turn_rounds = 6;
// Simulation-only turn profile. These are planning parameters, not Servo gains.
constexpr double turn_landing_preview = 1.2; // upcoming single-leg yaw intervals
constexpr double turn_ik_height_weight = 10.;
constexpr double turn_heading_correction = 1.5;
constexpr double turn_anchor_seconds = .80;
constexpr double online_turn_substep = 10.0 * 0.017453292519943295;
// During larger yaw transfers the four-DOF IK must trade off lateral reach
// against sole alignment. Keep the support anchors and normal cost unchanged.
constexpr double keyboard_turn_lateral_weight = 0.10;
constexpr double keyboard_turn_exit_time = 0.80;

// The 185 mm sole reference reaches J2/J6/J10/J14=69.5 deg: the 70 deg
// model range with its existing 0.5 deg IK guard. v3 shortens only the moving
// swing from 3.25 to 2.95 s and raises the reference cap by 10 percent.
// Support/landing confirmation and pump/valve timing are not accelerated.
constexpr double swing_clearance = 0.185;
constexpr double cycle_time = 3.25;
constexpr double servo_cycle_time = 2.95;
// Only forward segmented/keyboard motion: shorten the middle of each swing.
// Backward/turns, initial lift, terminal descent and all support gates stay.
constexpr double forward_swing_time_saving = 0.08;
// FR-first optimized four-round motor export: protect rear-left contact
// during the first swing of round four. Other swings keep their own timing.
constexpr double forward_fr_round4_saving = 0.06;
// Forward-only terminal planning: freeze feedback only after final anchoring
// and a continuously loaded, level, low-speed pose. Native gates stay intact.
constexpr bool forward_terminal_feedback_hold = true;
constexpr double body_shift_time = 1.20;
constexpr double body_shift_settle_time = 0.20;
constexpr double online_round_settle_time = 1.00;
constexpr double touchdown_min_time = 0.08;
constexpr double touchdown_max_time = 0.55;
constexpr double touchdown_force_threshold = 5.0;
constexpr double touchdown_confirm_time = 0.04;
constexpr double lift_fraction = 0.18;
constexpr double travel_fraction = 0.52;
constexpr double lower_fraction = 0.30;

constexpr double max_body_support_shift_x = 0.0;
constexpr double max_body_support_shift_y = 0.015;
// Pure turns keep their rotation centre fixed. An alternating COM shift
// towards the current support triangle leaves the next diagonal leg loaded
// at release; there is no grounded body-shift stage to undo that preload.
constexpr double max_turn_body_support_shift_x = 0.0;
constexpr double max_right_turn_body_support_shift_x = 0.0;
constexpr double max_turn_body_support_shift_y = 0.0;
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
// During a turn, J1 is the useful yaw-producing degree of freedom.  Keeping
// the same zero-posture penalty as the other joints makes the IK spend reach
// in J2/J3 instead and can unload a support foot during a long accumulated
// turn.  The physical/model joint limit remains unchanged at +/-90 deg.
constexpr double turn_j1_posture_weight = 0.01;
constexpr double ik_damping = 1.0e-4;
constexpr double ik_max_step = 0.035;

// A fixed 0.20 s settling delay is not enough after every accumulated turn.
// Wait for all three intended support soles to carry load before lifting, but
// retain a bounded timeout so a bad stance cannot hang the controller.
constexpr double body_shift_load_timeout = 1.20;
constexpr double support_load_recovery_limit = 0.008;
constexpr double support_load_recovery_speed = 0.010;

constexpr double joint_kp = 135.0;
constexpr double joint_kd = 3.0;
constexpr double max_reference_speed = 80.0 * 0.017453292519943295;
constexpr double servo_reference_speed = 88.0 * 0.017453292519943295;

// Simulated Servo only. Fixed PD across both speed profiles. Do not read
// board calibration, device names, trial flags or persistent configuration.
namespace servo {
constexpr double stance_kp = 60., stance_kd = 1.2;
constexpr double lift_kp = 30., swing_kp = 20., swing_kd = .4;
constexpr double torque_budget = 20., integral_limit = 6.;
constexpr double swing_bias_scale = .1, swing_bias_slew = 3.;
constexpr double gate_error_degrees = 5.;
}

} // namespace v0_r4
