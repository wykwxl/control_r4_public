#include "r4_position/trajectory.hpp"
#include "r4_admission.hpp"
// Minimum frozen-planner snapshot. Evaluation is unchanged; no installed project is required.
#include "study_plan.hpp"
#include "backward_plan.hpp"
#include "frozen_tables.hpp"
#include <set>
#include <utility>

namespace r4_mvp {
namespace {
void require(bool yes,const std::string& why){if(!yes)throw std::invalid_argument(why);}
void validate_command(const PositionCommand& c){
 require(std::isfinite(c.planned_time_s)&&c.planned_time_s>=0,"INVALID_COMMAND_TIME");
 for(std::size_t k=0;k<axes;++k){
  require(c.joint_names[k]==logical_joints()[k].name,"LOGICAL_AXIS_ORDER_MISMATCH");
  require(std::isfinite(c.q_target_rad[k]),"NONFINITE_POSITION_COMMAND");
  require(c.q_target_rad[k]>=admitted::minimum[k]&&c.q_target_rad[k]<=admitted::maximum[k],"POSITION_LIMIT");
 }
}
}
void FrozenConfig::validate()const{
 const std::array<double,9> got={j1_swing_deg,j1_support_deg,alpha3,j2_lift_deg,double(j4_hold_home),cycle_s,home_reference_s,command_interval_s,double(cycles)};
 for(double x:got)require(std::isfinite(x),"NONFINITE_CONFIGURATION");
 require(j1_swing_deg==40&&j1_support_deg==3&&alpha3==.90&&j2_lift_deg==35&&j4_hold_home&&cycle_s==7&&home_reference_s==3&&command_interval_s==.01,"UNADMITTED_PROFILE: only J140_A090 with HOME-held J4 is accepted");
 require(cycles==2||cycles==4||cycles==8,"Only continuous 2/4/8 cycle reference exports");
}
const std::array<LogicalJoint,axes>& logical_joints(){
 static const auto joints=[](){std::array<LogicalJoint,axes> a{};for(std::size_t k=0;k<axes;++k){
  const std::string leg=angle_v1::config::legs[k/4];const bool left=k/4==0||k/4==2;
  const auto expected=leg+"_j"+std::to_string(k%4+1);
  require(expected==admitted::names[k],"FROZEN_MODEL_LOGICAL_NAME_MISMATCH");
  a[k]={k,expected,leg,left?"LEFT":"RIGHT",k/4==0||k/4==3?"A_FL_RR":"B_FR_RL",unsigned(k%4+1),admitted::minimum[k],admitted::maximum[k]};
 }return a;}();return joints;
}
const char* admitted_model_sha256(){return admitted::model_sha;}
const char* admitted_lock_sha256(){return admitted::lock_sha;}
struct Planner::Impl {
 FrozenConfig config;StudyPlan plan;
 static angle_v1::Limits limits(){
  angle_v1::Limits l;l.minimum=admitted::minimum;l.maximum=admitted::maximum;
  // Original V2.7 metadata, deliberately not revived as reference rejection gates.
  l.velocity.fill(angle_v1::rad(30));l.acceleration.fill(angle_v1::rad(50));return l;
 }
 static FrozenConfig checked(FrozenConfig cfg){cfg.validate();return cfg;}
 explicit Impl(FrozenConfig cfg):config(checked(cfg)),plan(
  frozen_tables::startup(),
  frozen_tables::steady(),
  config.cycles,limits(),angle_v18::candidate("J140_A090"),false,config.alpha3,1){
  require(plan.total()==config.home_reference_s+config.cycles*config.cycle_s,"UNEXPECTED_TOTAL_DURATION");
  for(const auto& ch:plan.channels){
   auto e=ch.curve.extrema();const double delta=std::abs(ch.goal-ch.start),T=ch.duration;
   require(e.pv.magnitude*delta/T<=admitted::velocity_peak_rad_s[ch.axis]+1e-11,"DERIVATIVE_ADMISSION_CHANGED_V");
   require(e.pa.magnitude*delta/T/T<=admitted::acceleration_peak_rad_s2[ch.axis]+1e-11,"DERIVATIVE_ADMISSION_CHANGED_A");
   require(e.pj.magnitude*delta/T/T/T<=admitted::jerk_peak_rad_s3[ch.axis]+1e-10,"DERIVATIVE_ADMISSION_CHANGED_J");
  }
 }
};
Planner::Planner(FrozenConfig c):impl_(std::make_unique<Impl>(c)){}
Planner::~Planner()=default;Planner::Planner(Planner&&)noexcept=default;Planner& Planner::operator=(Planner&&)noexcept=default;
double Planner::total_s()const{return impl_->plan.total();}
const FrozenConfig& Planner::config()const{return impl_->config;}
ReferenceSample Planner::sample(double t)const{
 require(std::isfinite(t)&&t>=0,"INVALID_REFERENCE_TIME");const auto& plan=impl_->plan;
 const auto ref=plan.sample(t);ReferenceSample s;s.time_s=t;s.q_ref=ref.q;s.dq_ref=ref.dq;s.ddq_ref=ref.ddq;s.reference_complete=ref.complete;
 // Same right-sided channel/jerk convention used by frozen preflight exporter.
 for(const auto& ch:plan.channels)if(t>=ch.begin&&t<ch.end)s.jerk_ref[ch.axis]=ch.curve.jerk(t-ch.begin)[ch.axis];
 if(t<3){s.phase="HOME_REFERENCE";s.cycle_kind="reference_only";s.scheduled_group="NONE";s.home_reference_only=true;}
 else if(t>=total_s()) {s.phase="COMPLETE_HOLD";s.cycle_kind="reference_complete";s.cycle_index=config().cycles;s.scheduled_group="NONE";}
 else {const auto& seg=plan.segments.at(plan.index(t));s.cycle_index=seg.cycle;s.phase=seg.target.name;s.cycle_kind=seg.cycle==1?"startup":"steady";s.scheduled_group=seg.within>=4?"B_FR_RL":"A_FL_RR";require(s.cycle_index>=1&&s.cycle_index<=config().cycles,"CYCLE_INDEX_OUT_OF_RANGE");}
 s.channel_state=t>=total_s()?"J2 HOLD; J1/J3 HOLD":plan.channel_state(t);
 s.channel_state += "; J4 HOME HOLD (driver feedback required)";
 for(std::size_t k=0;k<axes;++k)require(std::isfinite(s.q_ref[k])&&std::isfinite(s.dq_ref[k])&&std::isfinite(s.ddq_ref[k])&&std::isfinite(s.jerk_ref[k])&&s.q_ref[k]>=admitted::minimum[k]&&s.q_ref[k]<=admitted::maximum[k],"INVALID_REFERENCE_AXIS");
 s.valid=s.q_valid=s.dq_valid=s.ddq_valid=true;return s;
}
std::vector<BoundaryCheck> Planner::boundaries()const{
 const auto& p=impl_->plan;std::set<double> knots={0,3,p.total()};for(const auto& ch:p.channels){knots.insert(ch.begin);knots.insert(ch.end);}for(const auto& seg:p.segments){knots.insert(seg.begin);knots.insert(seg.end);}
 std::vector<BoundaryCheck> out;
 for(double t:knots){auto l=p.sample_side(t,true),r=p.sample_side(t,false);BoundaryCheck b{t,0,0,0};for(std::size_t k=0;k<axes;++k){b.max_q_jump_rad=std::max(b.max_q_jump_rad,std::abs(l.q[k]-r.q[k]));b.max_dq_jump_rad_s=std::max(b.max_dq_jump_rad_s,std::abs(l.dq[k]-r.dq[k]));b.max_ddq_jump_rad_s2=std::max(b.max_ddq_jump_rad_s2,std::abs(l.ddq[k]-r.ddq[k]));}require(b.max_q_jump_rad==0&&b.max_dq_jump_rad_s==0&&b.max_ddq_jump_rad_s2==0,"ORIGINAL_C2_BOUNDARY_FAILURE");out.push_back(b);}return out;
}
std::array<AxisExtrema,axes> Planner::extrema()const{
 std::array<AxisExtrema,axes> out{};
 for(const auto& ch:impl_->plan.channels){auto e=ch.curve.extrema();auto& x=out[ch.axis];double d=std::abs(ch.goal-ch.start),T=ch.duration;
  const double v=e.pv.magnitude*d/T,a=e.pa.magnitude*d/T/T,j=e.pj.magnitude*d/T/T/T;
  if(v>x.velocity_rad_s){x.velocity_rad_s=v;x.velocity_time_s=ch.begin+e.pv.u*T;}
  if(a>x.acceleration_rad_s2){x.acceleration_rad_s2=a;x.acceleration_time_s=ch.begin+e.pa.u*T;}
  if(j>x.jerk_rad_s3){x.jerk_rad_s3=j;x.jerk_time_s=ch.begin+e.pj.u*T;}
 }return out;
}
struct BackwardPlanner::Impl {
 unsigned cycles;BackwardPlan plan;
 static unsigned checked(unsigned value){require(value==2||value==4||value==8,"Only continuous 2/4/8 cycle backward references");return value;}
 static angle_v1::Limits limits(){angle_v1::Limits l;l.minimum=admitted::minimum;l.maximum=admitted::maximum;l.velocity.fill(angle_v1::rad(30));l.acceleration.fill(angle_v1::rad(50));return l;}
 explicit Impl(unsigned value):cycles(checked(value)),plan(frozen_tables::startup(),frozen_tables::steady(),cycles,limits(),angle_v18::candidate("J140_A090"),false,.9,1){
  require(plan.total()==3+7*cycles,"UNEXPECTED_BACKWARD_TOTAL_DURATION");
  for(const auto& ch:plan.channels){auto e=ch.curve.extrema();const double delta=std::abs(ch.goal-ch.start),T=ch.duration;require(e.pv.magnitude*delta/T<=admitted::velocity_peak_rad_s[ch.axis]+1e-11,"BACKWARD_DERIVATIVE_ADMISSION_CHANGED_V");require(e.pa.magnitude*delta/T/T<=admitted::acceleration_peak_rad_s2[ch.axis]+1e-11,"BACKWARD_DERIVATIVE_ADMISSION_CHANGED_A");require(e.pj.magnitude*delta/T/T/T<=admitted::jerk_peak_rad_s3[ch.axis]+1e-10,"BACKWARD_DERIVATIVE_ADMISSION_CHANGED_J");}
 }
};
BackwardPlanner::BackwardPlanner(unsigned cycles):impl_(std::make_unique<Impl>(cycles)){}
BackwardPlanner::~BackwardPlanner()=default;BackwardPlanner::BackwardPlanner(BackwardPlanner&&)noexcept=default;BackwardPlanner& BackwardPlanner::operator=(BackwardPlanner&&)noexcept=default;
double BackwardPlanner::total_s()const{return impl_->plan.total();}
ReferenceSample BackwardPlanner::sample(double t)const{
 require(std::isfinite(t)&&t>=0,"INVALID_BACKWARD_REFERENCE_TIME");const auto& plan=impl_->plan;const auto ref=plan.sample(t);ReferenceSample s;s.time_s=t;s.q_ref=ref.q;s.dq_ref=ref.dq;s.ddq_ref=ref.ddq;s.reference_complete=ref.complete;
 for(const auto& ch:plan.channels)if(t>=ch.begin&&t<ch.end)s.jerk_ref[ch.axis]=ch.curve.jerk(t-ch.begin)[ch.axis];
 if(t<3){s.phase="HOME_REFERENCE";s.cycle_kind="backward_reference_only";s.scheduled_group="NONE";s.home_reference_only=true;}
 else if(t>=total_s()){s.phase="COMPLETE_HOLD";s.cycle_kind="backward_reference_complete";s.cycle_index=impl_->cycles;s.scheduled_group="NONE";}
 else{const auto& seg=plan.segments.at(plan.index(t));s.cycle_index=seg.cycle;s.phase=seg.target.name;s.cycle_kind=seg.cycle==1?"backward_startup":"backward_steady";s.scheduled_group=seg.within>=4?"B_FR_RL":"A_FL_RR";}
 s.channel_state=t>=total_s()?"J2 HOLD; J1/J3 HOLD":"BACKWARD; "+plan.channel_state(t);s.channel_state += "; J4 HOME HOLD (driver feedback required)";
 for(std::size_t k=0;k<axes;++k)require(std::isfinite(s.q_ref[k])&&std::isfinite(s.dq_ref[k])&&std::isfinite(s.ddq_ref[k])&&std::isfinite(s.jerk_ref[k])&&s.q_ref[k]>=admitted::minimum[k]&&s.q_ref[k]<=admitted::maximum[k],"INVALID_BACKWARD_REFERENCE_AXIS");
 s.valid=s.q_valid=s.dq_valid=s.ddq_valid=true;return s;
}
std::array<AxisExtrema,axes> BackwardPlanner::extrema()const{
 std::array<AxisExtrema,axes> out{};for(const auto& ch:impl_->plan.channels){auto e=ch.curve.extrema();auto& x=out[ch.axis];double d=std::abs(ch.goal-ch.start),T=ch.duration;const double v=e.pv.magnitude*d/T,a=e.pa.magnitude*d/T/T,j=e.pj.magnitude*d/T/T/T;if(v>x.velocity_rad_s){x.velocity_rad_s=v;x.velocity_time_s=ch.begin+e.pv.u*T;}if(a>x.acceleration_rad_s2){x.acceleration_rad_s2=a;x.acceleration_time_s=ch.begin+e.pa.u*T;}if(j>x.jerk_rad_s3){x.jerk_rad_s3=j;x.jerk_time_s=ch.begin+e.pj.u*T;}}return out;
}
PositionCommand command_from_vectors(std::uint64_t sequence,double time,const std::vector<std::string>& names,const std::vector<double>& q){
 require(names.size()==axes&&q.size()==axes,"AXIS_COUNT_MUST_BE_16");PositionCommand c;c.sequence=sequence;c.planned_time_s=time;std::copy(names.begin(),names.end(),c.joint_names.begin());std::copy(q.begin(),q.end(),c.q_target_rad.begin());validate_command(c);return c;
}
PositionCommand position_command(const ReferenceSample& s,std::uint64_t seq){
 require(s.valid&&s.q_valid,"INVALID_SAMPLE_FOR_COMMAND");PositionCommand c;c.sequence=seq;c.planned_time_s=s.time_s;c.q_target_rad=s.q_ref;for(std::size_t k=0;k<axes;++k)c.joint_names[k]=logical_joints()[k].name;validate_command(c);return c;
}
MockFeedback MockPositionBackend::submit(const PositionCommand& c){
 validate_command(c);require(c.sequence==count_,"COMMAND_SEQUENCE_MISMATCH");
 if(have_)require(c.planned_time_s>last_.planned_time_s&&std::abs(c.planned_time_s-last_.planned_time_s-.01)<1e-10,"100HZ_LOGICAL_TIME_GAP_OR_REVERSAL");
 else require(c.planned_time_s==0,"FIRST_COMMAND_MUST_HAVE_LOGICAL_TIME_ZERO");
 last_=c;have_=true;++count_;return {c.planned_time_s,c.q_target_rad,false,"SYNTHETIC_TARGET_ECHO_NOT_MEASURED"};
}
} // namespace r4_mvp
