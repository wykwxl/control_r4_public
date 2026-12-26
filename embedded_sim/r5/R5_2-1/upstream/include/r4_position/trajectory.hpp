#pragma once
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace r4_mvp {
constexpr std::size_t axes=16;
using Axes=std::array<double,axes>;
// Degrees only in this explicitly named input structure. Public references use radians.
struct FrozenConfig {
 double j1_swing_deg=40,j1_support_deg=3,alpha3=.90;
 double j2_lift_deg=35;bool j4_hold_home=true;
 double cycle_s=7,home_reference_s=3,command_interval_s=.01;
 unsigned cycles=8;
 void validate()const;
};
struct LogicalJoint {
 std::size_t index;std::string name,leg,side,diagonal_group;
 unsigned leg_joint;double minimum_rad,maximum_rad;
 // No motor ID, bus, encoder zero or physical motor direction is defined here.
};
const std::array<LogicalJoint,axes>& logical_joints();
const char* admitted_model_sha256();
const char* admitted_lock_sha256();
struct ReferenceSample {
 double time_s=0;unsigned cycle_index=0;
 std::string cycle_kind,phase,scheduled_group,channel_state;
 Axes q_ref{},dq_ref{},ddq_ref{},jerk_ref{};
 bool valid=false,q_valid=false,dq_valid=false,ddq_valid=false,reference_complete=false;
 bool home_reference_only=false;
};
struct BoundaryCheck {double time_s,max_q_jump_rad,max_dq_jump_rad_s,max_ddq_jump_rad_s2;};
struct AxisExtrema {
 double velocity_rad_s=0,velocity_time_s=0,acceleration_rad_s2=0,acceleration_time_s=0,jerk_rad_s3=0,jerk_time_s=0;
};
class Planner {
 struct Impl;std::unique_ptr<Impl> impl_;
 public:
 explicit Planner(FrozenConfig config={});
 ~Planner();Planner(Planner&&)noexcept;Planner& operator=(Planner&&)noexcept;
 Planner(const Planner&)=delete;Planner& operator=(const Planner&)=delete;
 // Stateless random-access math. The command stream separately enforces monotone time.
 ReferenceSample sample(double time_s)const;
 double total_s()const;
 const FrozenConfig& config()const;
 std::vector<BoundaryCheck> boundaries()const;
 std::array<AxisExtrema,axes> extrema()const;
};
// Exact trajectory math from R4_J1_40_J4_Hold_Backward_Position_V1. It uses
// the same logical axes and timing as Planner but exchanges horizontal
// swing/support endpoint roles instead of negating or time-reversing motion.
class BackwardPlanner {
 struct Impl;std::unique_ptr<Impl> impl_;
 public:
 explicit BackwardPlanner(unsigned cycles=2);
 ~BackwardPlanner();BackwardPlanner(BackwardPlanner&&)noexcept;
 BackwardPlanner& operator=(BackwardPlanner&&)noexcept;
 BackwardPlanner(const BackwardPlanner&)=delete;
 BackwardPlanner& operator=(const BackwardPlanner&)=delete;
 ReferenceSample sample(double time_s)const;
 double total_s()const;
 std::array<AxisExtrema,axes> extrema()const;
};
struct PositionCommand {
 std::uint64_t sequence=0;double planned_time_s=0;
 std::array<std::string,axes> joint_names{};Axes q_target_rad{};
};
PositionCommand command_from_vectors(std::uint64_t sequence,double planned_time_s,
 const std::vector<std::string>& names,const std::vector<double>& targets);
PositionCommand position_command(const ReferenceSample& sample,std::uint64_t sequence);
struct MockFeedback {
 double logical_time_s=0;Axes echoed_target_rad{};
 bool is_physical=false;
 std::string source="SYNTHETIC_TARGET_ECHO_NOT_MEASURED";
};
// No port/SDK/socket/transport is present. Echo feedback is not a plant model.
class MockPositionBackend {
 bool have_=false;PositionCommand last_{};std::uint64_t count_=0;
 public:
 MockFeedback submit(const PositionCommand& command);
 std::uint64_t recorded_count()const{return count_;}
};
} // namespace r4_mvp
