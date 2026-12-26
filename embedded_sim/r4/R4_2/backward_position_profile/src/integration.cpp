#include "r4_position/integration.hpp"
#include <fstream>
#include <sstream>
#include <set>
#include <cmath>
#include <algorithm>
namespace r4_position {namespace {
void need(bool b,const std::string&s){if(!b)throw std::invalid_argument(s);}
std::vector<std::string> split(std::string line){if(!line.empty()&&line.back()=='\r')line.pop_back();std::vector<std::string>r;std::stringstream f(line);std::string x;while(std::getline(f,x,','))r.push_back(x);if(!line.empty()&&line.back()==',')r.push_back("");return r;}
double number(const std::string&s){std::size_t n=0;double v=std::stod(s,&n);need(n==s.size()&&std::isfinite(v),"NONFINITE_OR_INVALID_CALIBRATION");return v;}
double value(const std::optional<double>&v,const char*n){need(v.has_value()&&std::isfinite(*v),std::string("UNCALIBRATED_")+n);return *v;}
int integer(const std::string&s){double v=number(s);need(std::floor(v)==v&&v>=-2147483647.&&v<=2147483647.,"INVALID_INTEGER");return int(v);}
void axis_valid(const AxisCalibration&c,std::size_t k){
 need(c.joint==r4_mvp::logical_joints()[k].name,"CALIBRATION_JOINT_ORDER");need(c.verified&&!c.bus.empty()&&c.motor_id&&*c.motor_id>=0&&c.direction&&(*c.direction==1||*c.direction==-1),"UNCALIBRATED_MAPPING");
 need(value(c.gear_ratio,"GEAR")>0,"INVALID_GEAR");value(c.joint_zero_rad,"JOINT_ZERO");value(c.motor_zero_rad,"MOTOR_ZERO");need(value(c.joint_min_rad,"JOINT_MIN")<value(c.joint_max_rad,"JOINT_MAX"),"INVALID_JOINT_LIMITS");need(value(c.motor_min_rad,"MOTOR_MIN")<value(c.motor_max_rad,"MOTOR_MAX"),"INVALID_MOTOR_LIMITS");need(value(c.motor_vmax_rad_s,"MOTOR_VMAX")>0&&value(c.motor_amax_rad_s2,"MOTOR_AMAX")>0,"INVALID_MOTOR_DERIVATIVE_LIMITS");
}
double motor(double q,const AxisCalibration&c){need(std::isfinite(q)&&q>=*c.joint_min_rad&&q<=*c.joint_max_rad,"CALIBRATED_JOINT_LIMIT");double x=*c.motor_zero_rad+(*c.direction) * (*c.gear_ratio)*(q-*c.joint_zero_rad);need(std::isfinite(x)&&x>=*c.motor_min_rad&&x<=*c.motor_max_rad,"CALIBRATED_MOTOR_LIMIT");return x;}
}
Calibration Calibration::load_csv(const std::string&path){
 std::ifstream f(path);need(bool(f),"MISSING_CALIBRATION_FILE");std::string line;std::getline(f,line);auto h=split(line);const std::vector<std::string>expected={"joint","bus","motor_id","direction","gear_ratio","joint_zero_rad","motor_zero_rad","joint_min_rad","joint_max_rad","motor_min_rad","motor_max_rad","motor_vmax_rad_s","motor_amax_rad_s2","verified"};need(h==expected,"CALIBRATION_HEADER");Calibration out;std::size_t k=0;
 while(std::getline(f,line)){if(line.empty())continue;need(k<axes,"CALIBRATION_TOO_MANY_AXES");auto x=split(line);need(x.size()==14,"CALIBRATION_COLUMN_COUNT");auto&c=out.axis[k++];c.joint=x[0];c.bus=x[1];if(!x[2].empty())c.motor_id=integer(x[2]);if(!x[3].empty())c.direction=integer(x[3]);std::optional<double>*v[]={&c.gear_ratio,&c.joint_zero_rad,&c.motor_zero_rad,&c.joint_min_rad,&c.joint_max_rad,&c.motor_min_rad,&c.motor_max_rad,&c.motor_vmax_rad_s,&c.motor_amax_rad_s2};for(int i=0;i<9;++i)if(!x[i+4].empty())*v[i]=number(x[i+4]);need(x[13]=="0"||x[13]=="1","CALIBRATION_VERIFIED_FLAG");c.verified=x[13]=="1";}
 need(k==axes,"CALIBRATION_REQUIRES16");return out;
}
void Calibration::validate(const r4_mvp::Planner&p)const{
 std::set<std::pair<std::string,int>>unique;auto ext=p.extrema();
 for(std::size_t k=0;k<axes;++k){auto&c=axis[k];axis_valid(c,k);need(unique.emplace(c.bus,*c.motor_id).second,"DUPLICATE_BUS_AND_MOTOR_ID");need(*c.gear_ratio*ext[k].velocity_rad_s<=*c.motor_vmax_rad_s&&*c.gear_ratio*ext[k].acceleration_rad_s2<=*c.motor_amax_rad_s2,"PROFILE_EXCEEDS_CALIBRATED_MOTOR_LIMITS");}
 // Profile is piecewise monotonic; all stage/channel endpoints certify its position range.
 for(auto b:p.boundaries()){auto s=p.sample(b.time_s);for(std::size_t k=0;k<axes;++k)motor(s.q_ref[k],axis[k]);}
}
void Readiness::validate()const{need(mechanical_limits&&zero_direction_gear&&profile40_j4_hold_reviewed&&driver_current_torque_limits&&j4_feedback_hold&&support&&emergency_stop&&stop_strategy&&throughput100hz&&sync_skew&&feedback_timing&&monitor_policy,"HARDWARE_READINESS_NOT_CONFIRMED");}
void MonitorPolicy::validate()const{for(double x:{feedback_timeout_s,command_deadline_s,start_position_tolerance_rad,start_speed_tolerance_rad_s,j4_hold_error_limit_rad})need(std::isfinite(x)&&x>0,"INVALID_MONITOR_POLICY");}
double logical_from_motor(double q,const AxisCalibration&c){std::size_t k=0;while(k<axes&&r4_mvp::logical_joints()[k].name!=c.joint)++k;need(k<axes,"UNKNOWN_INVERSE_JOINT");axis_valid(c,k);need(std::isfinite(q)&&q>=*c.motor_min_rad&&q<=*c.motor_max_rad,"INVERSE_MOTOR_LIMIT");double result=*c.joint_zero_rad+(q-*c.motor_zero_rad)/((*c.direction) * (*c.gear_ratio));need(std::isfinite(result)&&result>=*c.joint_min_rad&&result<=*c.joint_max_rad,"INVERSE_JOINT_LIMIT");return result;}
Batch map_sample(const r4_mvp::ReferenceSample&s,std::uint64_t sequence,const Calibration&c){
 need(s.valid&&s.q_valid&&std::isfinite(s.time_s)&&s.time_s>=0,"INVALID_LOGICAL_REFERENCE");Batch b;b.sequence=sequence;b.logical_time_s=s.time_s;b.cycle_index=s.cycle_index;b.phase=s.phase;b.channel_state=s.channel_state;b.logical_position_rad=s.q_ref;
 std::set<std::pair<std::string,int>>ids;
 for(std::size_t k=0;k<axes;++k){axis_valid(c.axis[k],k);auto&x=c.axis[k];need(ids.emplace(x.bus,*x.motor_id).second,"DUPLICATE_BUS_AND_MOTOR_ID");b.motors[k]={x.joint,x.bus,*x.motor_id,motor(s.q_ref[k],x)};}
 return b;
}
bool MockBackend::submit(const Batch&b){if(fail_at&&submitted==*fail_at)return false;last=b;++submitted;return true;}
void MockBackend::stop_requested(const std::string&)noexcept{++stop_requests;}
Feedback MockBackend::feedback(double now,std::uint64_t sequence)const{Feedback f;f.valid=true;f.source="SYNTHETIC_MOCK_TARGET_ECHO_NOT_ENCODER";f.sampled_wall_s=f.received_wall_s=now;f.sequence=sequence;for(std::size_t k=0;k<axes;++k)f.names[k]=r4_mvp::logical_joints()[k].name;if(last)f.q_rad=last->logical_position_rad;return f;}
Session::Session(const r4_mvp::Planner&p,Calibration c,Readiness r,PositionBackend&b,MonitorPolicy policy):planner_(p),calibration_(std::move(c)),readiness_(r),policy_(policy),backend_(b){policy_.validate();}
void Session::check_feedback(const Feedback&f,double now){
 need(std::isfinite(now)&&now>=0&&now>=last_wall_,"WALL_TIME_REVERSED");need(f.valid&&std::isfinite(f.sampled_wall_s)&&std::isfinite(f.received_wall_s)&&f.sampled_wall_s>=0&&f.sampled_wall_s<=f.received_wall_s&&f.received_wall_s<=now,"INVALID_FEEDBACK_TIME");need(now-f.sampled_wall_s<=policy_.feedback_timeout_s,"FEEDBACK_TIMEOUT");
 if(have_feedback_)need(f.sequence>last_feedback_&&f.sampled_wall_s>=last_sample_wall_&&f.received_wall_s>=last_receive_wall_,"FEEDBACK_SEQUENCE_OR_TIME_REVERSED");
 for(std::size_t k=0;k<axes;++k){need(f.names[k]==r4_mvp::logical_joints()[k].name,"FEEDBACK_JOINT_ORDER");need(std::isfinite(f.q_rad[k])&&std::isfinite(f.dq_rad_s[k]),"NONFINITE_FEEDBACK");if(state_==State::READY||state_==State::START){auto&c=calibration_.axis[k];need(f.q_rad[k]>=*c.joint_min_rad&&f.q_rad[k]<=*c.joint_max_rad,"FEEDBACK_JOINT_LIMIT");need(std::abs(f.dq_rad_s[k]* *c.gear_ratio)<=*c.motor_vmax_rad_s,"FEEDBACK_MOTOR_SPEED_LIMIT");if(k%4==3&&state_==State::START)need(std::abs(f.q_rad[k]-planner_.sample(0).q_ref[k])<=policy_.j4_hold_error_limit_rad,"J4_HOLD_POSITION_ERROR_"+f.names[k]);}}
 last_feedback_=f.sequence;have_feedback_=true;last_sample_wall_=f.sampled_wall_s;last_receive_wall_=f.received_wall_s;last_wall_=now;
}
void Session::hold_current(const Feedback&f,double now){need(state_!=State::FAULT,"FAULT_LATCHED");check_feedback(f,now);if(state_==State::START)backend_.stop_requested("HOLD_CURRENT_REQUEST_NO_PHYSICAL_STOP_GUARANTEE");hold_=f.q_rad;state_=State::HOLD_CURRENT;}
void Session::request_ready(const Feedback&f,double now){need(state_==State::HOLD_CURRENT||state_==State::STOPPED,"READY_STATE_INVALID");calibration_.validate(planner_);readiness_.validate();check_feedback(f,now);for(std::size_t k=0;k<axes;++k)motor(f.q_rad[k],calibration_.axis[k]);hold_=f.q_rad;state_=State::READY;}
void Session::start(const Feedback&f,double now){need(state_==State::READY,"EXPLICIT_READY_REQUIRED");check_feedback(f,now);auto q=planner_.sample(0).q_ref;for(std::size_t k=0;k<axes;++k)need(std::abs(f.q_rad[k]-q[k])<=policy_.start_position_tolerance_rad&&std::abs(f.dq_rad_s[k])<=policy_.start_speed_tolerance_rad_s,"INITIAL_REFERENCE_ALIGNMENT_REQUIRED_NO_AUTO_HOME");start_wall_=now;next_=0;state_=State::START;}
void Session::latch_fault(const std::string&s){if(first_fault_.empty())first_fault_=s;state_=State::FAULT;backend_.stop_requested(first_fault_);}
bool Session::tick(const Feedback&f,double now){
 need(state_==State::START,"EXECUTION_NOT_STARTED_OR_FAULT_LATCHED");
 try{check_feedback(f,now);double t=double(next_)*.01;need(std::abs(now-(start_wall_+t))<=policy_.command_deadline_s,"COMMAND_SCHEDULE_DEADLINE");if(t>=planner_.total_s()){state_=State::REFERENCE_COMPLETE;return false;}auto sample=planner_.sample(t);auto batch=map_sample(sample,next_,calibration_);need(backend_.submit(batch),"BACKEND_COMMUNICATION_FAILURE");++next_;return true;}catch(const std::exception&e){latch_fault(e.what());throw;}
}
void Session::stop(const std::string&reason){if(state_!=State::FAULT)state_=State::STOPPED;backend_.stop_requested(reason);}
} // namespace r4_position
