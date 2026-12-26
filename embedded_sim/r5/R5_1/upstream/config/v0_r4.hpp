#pragma once

namespace v0_r4 {

// V0-R4-1 inherits the R4 angle-servo profile with model-aware sole geometry.
// Values here are simulation references and must be re-identified before use
// on hardware.
constexpr double startup_time = 2.50;          // s, hold initialized low stance
constexpr double settle_time = 0.50;           // s, hold the low stance
constexpr double body_drop = 0.020;            // m, preserve ankle clearance on high swings
constexpr double step_length = 0.140;          // m, nominal stride per four-leg round
constexpr double turn_angle = 5.0 * 0.017453292519943295; // rad per four-leg round
// The 115 mm IK reference tracks to about 100 mm in contact simulation.
constexpr double swing_clearance = 0.115;      // m
constexpr double cycle_time = 1.25;            // s per leg
constexpr double body_shift_time = 1.20;       // s, C2 propulsion with all feet down
constexpr double body_shift_settle_time = 0.20; // s, stop before lifting
constexpr double touchdown_min_time = 0.08;    // s, establish ordinary contact
constexpr double touchdown_max_time = 0.55;    // s, landing timeout
constexpr double touchdown_force_threshold = 5.0; // N
constexpr double touchdown_confirm_time = 0.04; // s of continuous contact
constexpr double lift_fraction = 0.18;
constexpr double travel_fraction = 0.52;
constexpr double lower_fraction = 0.30;

// Reference displacements derived from the three-foot support triangle. They
// are position references only, not virtual forces or suction constraints.
constexpr double max_body_support_shift_x = 0.0; // m, keep longitudinal motion monotonic
constexpr double max_body_support_shift_y = 0.015; // m, avoid persistent lane offset
constexpr double support_center_margin = 0.020;     // m, conservative clearance

constexpr double initial_stance_widening = 0.017; // m per side
constexpr double swing_lateral_retraction = 0.10; // m inward per m lift
constexpr double base_feedback_gain = 0.8;
constexpr double base_feedback_limit = 0.050; // m
constexpr double attitude_feedback_gain = 0.8;
constexpr double attitude_feedback_limit = 0.10; // rad
constexpr double heading_integral_gain = 0.0; // 1/s
constexpr double heading_integral_limit = 0.10; // rad
constexpr double feedback_time_constant = 0.20; // s
constexpr double ik_position_weight = 100.0;
constexpr double ik_normal_weight = 80.0;
constexpr double ik_swing_j4_weight = 100.0; // bounded airborne ankle posture preference
constexpr double swing_j4_blend_fraction = 0.30; // smooth lift/landing transitions
constexpr double swing_j4_adjustment = 8.0 * 0.017453292519943295;
constexpr double swing_gravity_gain = 0.5; // simulation only; --gravity-gain 0 disables
constexpr double gravity_torque_limit = 2.0; // Nm, feedforward component only
constexpr double gravity_torque_rate = 4.0; // Nm/s
constexpr double collision_margin = 0.001; // m, candidate CAD pair clearance
constexpr double swing_travel_start = 0.15; // normalized swing phase
constexpr double swing_travel_end = 0.85;
constexpr double max_swing_body_excursion = 0.010; // m, measured X regression limit
constexpr double ik_lateral_weight = 0.20;
constexpr double minimum_visual_ground_clearance = -0.003; // m, solver tolerance

// Weak posture regularization; mirrored on the right legs.
constexpr double preferred_j1 = 0.0;
constexpr double preferred_j2 = 20.0 * 0.017453292519943295;
constexpr double preferred_j3 = 0.0;
constexpr double preferred_j4 = -20.0 * 0.017453292519943295;
constexpr double posture_weight = 0.10;
constexpr double ik_damping = 1.0e-4;
constexpr double ik_max_step = 0.035;

// The controller uses the selected XML model's actuator limits, not an
// independent larger software command. The validated default is torque20.
constexpr double joint_kp = 135.0;
constexpr double joint_kd = 3.0;
constexpr double max_reference_speed = 100.0 * 0.017453292519943295;

} // namespace v0_r4
