#pragma once
#include "trajectory.hpp"
#include <optional>
#include <limits>
namespace r4_position {
using r4_mvp::Axes;constexpr std::size_t axes=r4_mvp::axes;
inline constexpr const char* delivery_status="SIMULATION_VALIDATED_OFFLINE_ONLY";
inline constexpr bool hardware_validated=false;
enum class State { HOLD_CURRENT, READY, START, STOPPED, FAULT, REFERENCE_COMPLETE };
struct AxisCalibration {
 std::string joint,bus;std::optional<int> motor_id,direction;
 std::optional<double> gear_ratio,joint_zero_rad,motor_zero_rad,joint_min_rad,joint_max_rad,motor_min_rad,motor_max_rad,motor_vmax_rad_s,motor_amax_rad_s2;
 bool verified=false;
};
struct Calibration {
 std::array<AxisCalibration,axes> axis;
 static Calibration load_csv(const std::string& path);
 void validate(const r4_mvp::Planner& planner)const;
};
struct Readiness {
 bool mechanical_limits=false,zero_direction_gear=false,profile40_j4_hold_reviewed=false,driver_current_torque_limits=false,j4_feedback_hold=false,support=false,emergency_stop=false,stop_strategy=false,throughput100hz=false,sync_skew=false,feedback_timing=false,monitor_policy=false;
 void validate()const;
};
// Software test defaults only. Hardware team must separately approve these policies.
struct MonitorPolicy {double feedback_timeout_s=.05,command_deadline_s=.02,start_position_tolerance_rad=.008726646259971648,start_speed_tolerance_rad_s=.01,j4_hold_error_limit_rad=.08726646259971647;void validate()const;};
struct Feedback {
 std::array<std::string,axes> names;Axes q_rad{},dq_rad_s{};
 double sampled_wall_s=0,received_wall_s=0;std::uint64_t sequence=0;bool valid=false;
 std::string source; // Mock must say SYNTHETIC; actual adapter must identify its sensor source.
};
struct MotorTarget {std::string joint,bus;int motor_id=0;double motor_position_rad=0;};
struct Batch {
 std::uint64_t sequence=0;double logical_time_s=0;unsigned cycle_index=0;
 std::string phase,channel_state;Axes logical_position_rad{};std::array<MotorTarget,axes> motors;
};
// No SDK/serial/CAN implementation is supplied. No enable/energize operation exists.
class PositionBackend {public:virtual ~PositionBackend()=default;virtual bool submit(const Batch&)=0;virtual void stop_requested(const std::string&)noexcept=0;};
class MockBackend final:public PositionBackend {
 public:
 std::size_t submitted=0,stop_requests=0;std::optional<std::size_t> fail_at;std::optional<Batch> last;
 bool submit(const Batch&)override;void stop_requested(const std::string&)noexcept override;
 Feedback feedback(double now,std::uint64_t sequence)const;
};
Batch map_sample(const r4_mvp::ReferenceSample&,std::uint64_t sequence,const Calibration&);
double logical_from_motor(double motor_rad,const AxisCalibration&);
class Session {
 const r4_mvp::Planner& planner_;Calibration calibration_;Readiness readiness_;MonitorPolicy policy_;PositionBackend& backend_;
 State state_=State::HOLD_CURRENT;std::string first_fault_;std::uint64_t next_=0,last_feedback_=0;bool have_feedback_=false;
 double start_wall_=0,last_wall_=-1,last_sample_wall_=-1,last_receive_wall_=-1;Axes hold_{};
 void check_feedback(const Feedback&,double now);
 void latch_fault(const std::string&);
 public:
 Session(const r4_mvp::Planner&,Calibration,Readiness,PositionBackend&,MonitorPolicy={});
 void hold_current(const Feedback&,double now); // caches a logical hold; never auto-dispatches or homes
 void request_ready(const Feedback&,double now); // requires complete calibration/readiness
 void start(const Feedback&,double now); // explicit; additionally requires alignment with the initial reference
 bool tick(const Feedback&,double now); // one full16 batch per call; caller supplies monotonic wall clock
 void stop(const std::string&reason="STOP_REQUESTED"); // logical gate/callback; not a physical stop guarantee
 State state()const{return state_;}const std::string& first_fault()const{return first_fault_;}std::uint64_t commands_sent()const{return next_;}
};
} // namespace r4_position
