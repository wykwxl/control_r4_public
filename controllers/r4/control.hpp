// 功能与用途：解析硬件配置与轨迹，实现模型坐标、电机端PD、有界支撑补偿及预测力矩预算检查。
#pragma once
#include "transport.hpp"
#include <iomanip>
#include <limits>
#include <map>
#include <sstream>

#ifndef R4_RELEASE_NAME
#define R4_RELEASE_NAME "R4_1"
#endif
#ifndef IM6014_R5_BACKEND
#define IM6014_R5_BACKEND 0
#endif
#ifndef IM6014_DEFAULT_CONFIG
#define IM6014_DEFAULT_CONFIG "runtime/R4_1/hardware.conf"
#endif
namespace r4 {
inline constexpr bool r5Backend=IM6014_R5_BACKEND!=0;
inline constexpr const char* supportedGaitsJson=r5Backend?"[\"R5_1\",\"R5_2\",\"R5_2-1\"]":"[\"R4_1\",\"R4_2\",\"R4_2-1\"]";
inline bool singleLegGait(const std::string& version){return version=="R4_1"||version=="R5_1";}
using Joints=std::array<double,16>;
using JointMask=std::array<bool,16>;
using Loads=std::array<double,4>;
inline Joints fullRigidity(){Joints out;out.fill(1);return out;}
inline std::string trim(std::string s) {
    const auto a=s.find_first_not_of(" \t\r\n");if(a==s.npos)return {};
    return s.substr(a,s.find_last_not_of(" \t\r\n")-a+1);
}
inline std::vector<std::string> split(const std::string& s,char separator=',') {
    std::vector<std::string> out;std::stringstream in(s);std::string item;
    while(std::getline(in,item,separator))out.push_back(trim(item));
    return out;
}
inline double number(const std::string& s) {
    std::size_t used=0;double x=std::stod(s,&used);
    if(used!=s.size()||!std::isfinite(x))throw std::runtime_error("invalid finite number: "+s);
    return x;
}
inline Joints array16(const std::string& s) {
    const auto fields=split(s);if(fields.size()!=16)throw std::runtime_error("expected exactly 16 joint values");
    Joints result{};for(int j=0;j<16;++j)result[j]=number(fields[j]);return result;
}
template<class T,std::size_t N>std::string joined(const std::array<T,N>& a) {
    std::ostringstream s;s<<std::setprecision(12);
    for(std::size_t i=0;i<N;++i)s<<(i?",":"")<<a[i];
    return s.str();
}
enum class J10Trial { Off, Kp30, Bias75 };
enum class J10TrialPhase { Inactive, SingleLeg, Raising, FaultHold };
inline constexpr int j10Axis=9;
inline constexpr int pid70J2Axis=1;
inline constexpr int pid70J6Axis=5;
inline constexpr int pid70J14Axis=13;
inline constexpr double pid70ReliefFraction=.25;
enum class Pid70Trial { Baseline, J2Bias75, J6Bias75, FrontBias75, ThreeLegBias, ThreeLegBias35, J6Kp28 };
struct Pid70Joint {
    int axis;
    double liftDirection,reliefLimit;
    double reliefFraction=pid70ReliefFraction;
};
inline constexpr Pid70Joint pid70Joint(Pid70Trial trial,int axis=pid70J6Axis) {
    if(trial==Pid70Trial::ThreeLegBias35) {
        const int selected=(axis==pid70J2Axis||axis==pid70J14Axis)?axis:pid70J6Axis;
        return {selected,selected==pid70J2Axis?1.:-1.,1.80,.35};
    }
    if(trial==Pid70Trial::ThreeLegBias&&axis==pid70J14Axis)return {pid70J14Axis,-1.,1.80,.35};
    const bool front=trial==Pid70Trial::FrontBias75||trial==Pid70Trial::ThreeLegBias;
    if(trial==Pid70Trial::J2Bias75||(front&&axis==pid70J2Axis))
        return {pid70J2Axis,1.,1.20};
    if(trial==Pid70Trial::J6Bias75||front)
        return {pid70J6Axis,-1.,std::numeric_limits<double>::infinity()};
    return {pid70J6Axis,-1.,0.};
}
struct Pid70Control {
    Pid70Trial trial=Pid70Trial::Baseline;
    bool raising=false,holdBias=false;
};
// The no-push single-foot task uses the supplied P003 swing gains only for
// its own run and holds. The shared calibrated configuration stays unchanged.
struct SingleSwingControl { bool active=false; };
inline const char* pid70TrialName(Pid70Trial trial) {
    if(trial==Pid70Trial::J2Bias75)return "j2_bias75";
    if(trial==Pid70Trial::J6Bias75)return "j6_bias75";
    if(trial==Pid70Trial::FrontBias75)return "front_bias75";
    if(trial==Pid70Trial::ThreeLegBias)return "three_leg_bias";
    if(trial==Pid70Trial::ThreeLegBias35)return "three_leg_bias35";
    if(trial==Pid70Trial::J6Kp28)return "j6_kp28";
    return "baseline";
}
inline const char* j10TrialName(J10Trial trial) {
    if(trial==J10Trial::Kp30)return "kp30";
    if(trial==J10Trial::Bias75)return "bias75";
    return "off";
}

struct Config {
    std::string version,path,trajectory;
    Ports ports{};
    Ids ids{};
    Joints sign{},zero{},lower{},upper{},stanceKp{},stanceKd{},swingKp{},swingKd{},budget{};
    bool calibrated=false,directionsValid=false,limitsValid=false,jointAngleLimits=false;
    // Original source samples run at 100Hz; only validated low-speed,
    // all-support boundaries may add settling cycles.
    double rate=100,integral=.5,deadband=.1*deg,blend=.5,tracking=2*deg,arrival=.5*deg,dwell=.3;
    double enable=1,home=10;
    double integralLimit=6,integralSlew=2,integralErrorLimit=10*deg;
    double integralRefSpeed=5*deg,integralVelocityError=5*deg,integralSettle=.15,integralHeadroom=.15;
    bool supportGate=true;
    double gateError=.5*deg,gateSpeed=2*deg,gateRefSpeed=1*deg,gateStep=.1*deg;
    double gateMin=.5,gateDwell=.3,gateTimeout=10,gateHeadroom=.15;
    J10Trial j10Trial=J10Trial::Off;
    std::map<std::string,std::string> entries;
};
inline bool singleSwingConfigReady(const Config& c) {
    if(!r5Backend||c.rate!=100.||!c.supportGate||c.j10Trial!=J10Trial::Off)return false;
    const double liftKp=c.swingKp[1];
    if(liftKp!=25.&&liftKp!=30.)return false;
    for(int j=0;j<16;++j)
        if(c.stanceKp[j]!=60.||c.stanceKd[j]!=1.2||c.swingKd[j]!=.4||c.budget[j]!=20.||
           c.swingKp[j]!=(j%4==1?liftKp:20.))return false;
    return true;
}
// Both profiles use the same lift-only PD override. Keep global PID70 calibration intact.
inline bool freeV3ConfigReady(const Config& c) {
    return singleSwingConfigReady(c)&&c.integralLimit==6.;
}
inline Config loadConfig(const std::string& path,bool routingOnly=false) {
    Config c;c.path=path;std::ifstream in(path);
    if(!in)throw std::runtime_error("configuration missing: "+path);
    std::string line;
    while(std::getline(in,line)) {
        line=trim(line);if(line.empty()||line[0]=='#')continue;
        const auto eq=line.find('=');if(eq==line.npos) {if(routingOnly)continue;throw std::runtime_error("configuration needs key=value");}
        const auto key=trim(line.substr(0,eq)),v=trim(line.substr(eq+1));
        if(c.entries.count(key)&&!routingOnly)throw std::runtime_error("duplicate config key: "+key);
        c.entries[key]=v;
    }
    auto get=[&](const std::string& key) {
        if(!c.entries.count(key))throw std::runtime_error("missing config key: "+key);
        return c.entries.at(key);
    };
    for(int ch=0;ch<4;++ch) {
        c.ports[ch]=get("port_"+std::string(legs[ch]));
        if(c.ports[ch].empty())throw std::runtime_error("empty port");
    }
    if(routingOnly){
        c.ids=defaultIds;
        try {
            const auto ids=array16(get("motor_ids"));
            for(int j=0;j<16;++j)if(ids[j]<0||ids[j]>14||ids[j]!=std::floor(ids[j]))throw std::runtime_error("bad ID");
            for(int j=0;j<16;++j)c.ids[j]=static_cast<int>(ids[j]);
        } catch(...) {} // Every legal address still receives STOP.
        return c;
    }
    // Routing IDs are always explicit; same ID on a different channel is valid.
    const auto ids=array16(get("motor_ids"));
    for(int j=0;j<16;++j) {
        if(ids[j]!=std::floor(ids[j])||ids[j]<0||ids[j]>14)throw std::runtime_error("motor ID must be an integer in 0..14");
        c.ids[j]=static_cast<int>(ids[j]);im6014::checkId(c.ids[j]);
        for(int k=(j/4)*4;k<j;++k)if(c.ids[k]==c.ids[j])throw std::runtime_error("duplicate ID on one physical channel");
    }
    std::set<std::string> allowed={"version","trajectory","port_front_left","port_front_right","port_rear_left","port_rear_right",
        "motor_ids","directions","zero_rad","zero_valid","directions_valid","limits_valid","lower_deg","upper_deg","joint_angle_limits_enabled",
        "stance_kp","stance_kd","swing_kp","swing_kd","torque_budget_nm","rate_hz","integral_gain_s_inv",
        "integral_deadband_deg","support_blend_s","tracking_scale_deg","arrival_tolerance_deg","arrival_dwell_s","enable_s","home_s",
        "integral_limit_nm","integral_slew_nm_s","integral_error_limit_deg","integral_reference_speed_deg_s",
        "integral_velocity_error_deg_s","integral_support_settle_s","integral_headroom_fraction",
        "support_gate_enabled","support_gate_error_deg","support_gate_speed_deg_s","support_gate_reference_speed_deg_s",
        "support_gate_position_step_deg","support_gate_min_s","support_gate_dwell_s","support_gate_timeout_s","support_gate_headroom_fraction"};
    if constexpr(r5Backend){allowed.insert("model_family");allowed.insert("model_sha256");allowed.insert("r5_1_j10_trial");}
    for(const auto& [key,v]:c.entries)if(!allowed.count(key))throw std::runtime_error("unknown config key: "+key);
    if constexpr(r5Backend) {
        if(get("model_family")!="R5"||get("model_sha256")!=R4_MODEL_SHA)
            throw std::runtime_error("R5 configuration model family/XML identity mismatch");
    }
    auto boolean=[&](const char* key) {const auto v=get(key);if(v!="true"&&v!="false")throw std::runtime_error("expected true/false");return v=="true";};
    c.version=get("version");c.trajectory=get("trajectory");c.sign=array16(get("directions"));c.zero=array16(get("zero_rad"));
    c.lower=array16(get("lower_deg"));c.upper=array16(get("upper_deg"));
    c.stanceKp=array16(get("stance_kp"));c.stanceKd=array16(get("stance_kd"));
    c.swingKp=array16(get("swing_kp"));c.swingKd=array16(get("swing_kd"));c.budget=array16(get("torque_budget_nm"));
    if constexpr(r5Backend) {
        if(const auto at=c.entries.find("r5_1_j10_trial");at!=c.entries.end()) {
            if(at->second=="kp30")c.j10Trial=J10Trial::Kp30;
            else if(at->second=="bias75")c.j10Trial=J10Trial::Bias75;
            else if(at->second!="off")throw std::runtime_error("r5_1_j10_trial must be off, kp30 or bias75");
        }
    }
    c.calibrated=boolean("zero_valid");c.directionsValid=boolean("directions_valid");c.limitsValid=boolean("limits_valid");
    // Missing keys on existing boards also select the requested unrestricted
    // policy; measured calibration need not be overwritten during deployment.
    if(c.entries.count("joint_angle_limits_enabled"))c.jointAngleLimits=boolean("joint_angle_limits_enabled");
    c.rate=number(get("rate_hz"));c.integral=number(get("integral_gain_s_inv"));
    c.deadband=number(get("integral_deadband_deg"))*deg;c.blend=number(get("support_blend_s"));
    c.tracking=number(get("tracking_scale_deg"))*deg;c.arrival=number(get("arrival_tolerance_deg"))*deg;
    c.dwell=number(get("arrival_dwell_s"));c.enable=number(get("enable_s"));c.home=number(get("home_s"));
    // Optional keys permit preserving a board's existing measured calibration.
    auto optional=[&](const char* key,double fallback){return c.entries.count(key)?number(get(key)):fallback;};
    c.integralLimit=optional("integral_limit_nm",c.integralLimit);
    c.integralSlew=optional("integral_slew_nm_s",c.integralSlew);
    c.integralErrorLimit=optional("integral_error_limit_deg",c.integralErrorLimit/deg)*deg;
    c.integralRefSpeed=optional("integral_reference_speed_deg_s",c.integralRefSpeed/deg)*deg;
    c.integralVelocityError=optional("integral_velocity_error_deg_s",c.integralVelocityError/deg)*deg;
    c.integralSettle=optional("integral_support_settle_s",c.integralSettle);
    c.integralHeadroom=optional("integral_headroom_fraction",c.integralHeadroom);
    if(c.entries.count("support_gate_enabled"))c.supportGate=boolean("support_gate_enabled");
    c.gateError=optional("support_gate_error_deg",c.gateError/deg)*deg;
    c.gateSpeed=optional("support_gate_speed_deg_s",c.gateSpeed/deg)*deg;
    c.gateRefSpeed=optional("support_gate_reference_speed_deg_s",c.gateRefSpeed/deg)*deg;
    c.gateStep=optional("support_gate_position_step_deg",c.gateStep/deg)*deg;
    c.gateMin=optional("support_gate_min_s",c.gateMin);c.gateDwell=optional("support_gate_dwell_s",c.gateDwell);
    c.gateTimeout=optional("support_gate_timeout_s",c.gateTimeout);c.gateHeadroom=optional("support_gate_headroom_fraction",c.gateHeadroom);
    for(int j=0;j<16;++j){c.lower[j]*=deg;c.upper[j]*=deg;}
    return c;
}
inline bool gaitVersion(const std::string& version) {
    if constexpr(r5Backend)return version=="R5_1"||version=="R5_2"||version=="R5_2-1";
    return version=="R4_1"||version=="R4_2"||version=="R4_2-1";
}
inline void validate(const Config& c,bool motion,const std::string& expected=R4_RELEASE_NAME) {
    if(!gaitVersion(expected)||c.version!=expected)throw std::runtime_error("configuration version must be "+expected);
    if(c.rate!=100||c.integral<0||c.deadband<0||c.blend<=0||c.tracking<=0||c.arrival<=0||c.dwell<=0||c.enable<=0||c.home<=0)
        throw std::runtime_error("invalid control period or profile");
    if(c.j10Trial!=J10Trial::Off&&(c.swingKp[j10Axis]!=25||c.swingKd[j10Axis]!=.4))
        throw std::runtime_error("R5_1 J10 trial requires baseline J10 swing gains 25/0.4");
    if(c.integralLimit<=0||c.integralSlew<=0||c.integralErrorLimit<=c.deadband||c.integralRefSpeed<=0||
       c.integralVelocityError<=0||c.integralSettle<0||c.integralHeadroom<0||c.integralHeadroom>=1||
       c.gateError<=0||c.gateSpeed<=0||c.gateRefSpeed<=0||c.gateStep<=0||c.gateMin<0||c.gateDwell<=0||
       c.gateTimeout<=c.gateMin+c.gateDwell||c.gateHeadroom<0||c.gateHeadroom>=1)
        throw std::runtime_error("invalid bounded-integral/support-gate settings");
    for(int j=0;j<16;++j) {
        if(c.jointAngleLimits&&(c.lower[j]>=c.upper[j]||c.lower[j]>0||c.upper[j]<0))throw std::runtime_error("joint range invalid or HOME outside range");
        if(c.budget[j]<=0||c.budget[j]>31.7)throw std::runtime_error("torque budget outside IM6014 protocol/rated peak range");
        for(double kp:{c.stanceKp[j],c.swingKp[j]})if(kp<=0)throw std::runtime_error("Kp must be positive");
        for(double kd:{c.stanceKd[j],c.swingKd[j]})if(kd<0)throw std::runtime_error("Kd must be nonnegative");
        im6014::rawGain(c.stanceKp[j],12800);im6014::rawGain(c.swingKp[j],12800);
        im6014::rawGain(c.stanceKd[j],51200);im6014::rawGain(c.swingKd[j],51200);
        if(motion&&(c.sign[j]!=1&&c.sign[j]!=-1))throw std::runtime_error("fill all 16 measured directions (+1/-1)");
    }
    if(motion&&(!c.calibrated||!c.directionsValid||(c.jointAngleLimits&&!c.limitsValid)))
        throw std::runtime_error("R4 hardware calibration incomplete: directions_valid and zero_valid required; limits_valid required only when joint angle limits are enabled");
}
inline void bounds(const Joints& q,const Config& c,const std::string& context,const JointMask* fresh=nullptr) {
    for(int j=0;j<16;++j) {
        if(fresh&&!(*fresh)[j])continue;
        if(!std::isfinite(q[j]))throw SafetyFault(label(j,c.ids[j])+": nonfinite "+context);
        if(c.jointAngleLimits&&(q[j]<c.lower[j]||q[j]>c.upper[j]))
            throw SafetyFault(label(j,c.ids[j])+": "+context+" outside configured joint range, deg="+std::to_string(q[j]/deg));
    }
}
inline void check(const Replies& r,const Config& c,int mode,bool allowStoppedTransition=false,const JointMask* fresh=nullptr) {
    for(int j=0;j<16;++j) {
        if(fresh&&!(*fresh)[j])continue;
        const auto& x=r[j];
        std::string failed;
        auto record=[&](bool invalid,const char* field) {
            if(invalid){if(!failed.empty())failed+=',';failed+=field;}
        };
        record(x.id!=c.ids[j],"id");
        record(x.mode!=mode&&!(allowStoppedTransition&&mode==1&&x.mode==0),"mode");
        record(x.timeout,"motor_timeout");record(x.error!=0,"error");record(x.warning!=0,"warning");
        record(x.driverC>70,"driver_C");record(x.windingC>80,"winding_C");
        record(x.voltage<16||x.voltage>85,"voltage_V");
        record(!std::isfinite(x.outputRad),"q_rad");record(!std::isfinite(x.speedRadS),"speed_rad_s");
        record(!std::isfinite(x.torqueNm),"torque_Nm");
        if(!failed.empty()) {
            std::ostringstream message;
            message<<std::setprecision(12)<<label(j,c.ids[j])
                <<": feedback state/drive fault/temperature/voltage invalid ["<<failed<<']'
                <<" expected_id="<<c.ids[j]<<" actual_id="<<x.id
                <<" expected_mode="<<mode<<" actual_mode="<<x.mode
                <<" stop_transition_allowed="<<allowStoppedTransition
                <<" motor_timeout="<<x.timeout<<" error=0x"<<std::hex<<x.error
                <<" warning=0x"<<x.warning<<std::dec
                <<" driver_C="<<x.driverC<<" winding_C="<<x.windingC<<" voltage_V="<<x.voltage
                <<" q_rad="<<x.outputRad<<" speed_rad_s="<<x.speedRadS<<" torque_Nm="<<x.torqueNm;
            throw SafetyFault(message.str());
        }
    }
}
inline Joints modelPosition(const Replies& r,const Config& c) {
    Joints q{};for(int j=0;j<16;++j)q[j]=c.sign[j]*(r[j].outputRad-c.zero[j]);return q;
}
inline std::vector<std::string> trajectoryHeader() {
    std::vector<std::string> h{"t_s","phase","swing_leg"};
    for(const char* suffix:{"_q_cmd_rad","_dq_cmd_rad_s","_tau_ff_nm"})
        for(const char* leg:legs)for(int j=1;j<=4;++j)h.push_back(std::string(leg)+"_j"+std::to_string(j)+suffix);
    for(const char* leg:legs)h.push_back(std::string(leg)+"_support");
    return h;
}
struct Reference {double t=0;std::string phase;int swing=-1;Joints q{},dq{},tau{};Loads load{{1,1,1,1}};};
inline std::vector<Reference> trajectory(const std::string& path,const Config& c,const std::string& version="") {
    std::ifstream in(path);if(!in)throw std::runtime_error("trajectory missing: "+path);
    std::string line;std::getline(in,line);
    const auto& selected=version.empty()?c.version:version;
    if(!gaitVersion(selected))throw std::runtime_error("unknown gait version");
    const std::string identity="# im6014_r4_trajectory version="+selected+" schema=1 rate_hz=100 model_sha256=" R4_MODEL_SHA;
    if(trim(line)!=identity)throw std::runtime_error("trajectory version/schema/model identity mismatch");
    std::getline(in,line);if(split(line)!=trajectoryHeader())throw std::runtime_error("trajectory needs 16-axis/4-support header (55 columns)");
    std::vector<Reference> refs;
    while(std::getline(in,line)) {
        if(trim(line).empty())continue;
        const auto f=split(line);if(f.size()!=55)throw std::runtime_error("trajectory row must contain 55 columns");
        Reference r;r.t=number(f[0]);r.phase=f[1];const double swing=number(f[2]);
        if(swing!=std::floor(swing)||swing< -1||swing>3||r.phase.empty())throw std::runtime_error("invalid trajectory phase/leg");
        r.swing=static_cast<int>(swing);
        for(int j=0;j<16;++j){r.q[j]=number(f[3+j]);r.dq[j]=number(f[19+j]);r.tau[j]=number(f[35+j]);
            if(std::abs(r.tau[j])>c.budget[j])throw std::runtime_error("trajectory feed-forward exceeds budget");
            command(c.ids[j],r.q[j],r.dq[j],c.stanceKp[j],c.stanceKd[j],r.tau[j]);}
        for(int l=0;l<4;++l){r.load[l]=number(f[51+l]);if(r.load[l]<0||r.load[l]>1)throw std::runtime_error("invalid support weight");}
        bounds(r.q,c,"trajectory target");
        if(refs.empty()?std::abs(r.t)>1e-9:std::abs(r.t-refs.back().t-.01)>1e-6)throw std::runtime_error("trajectory must start at 0 and use 100Hz timestamps");
        refs.push_back(r);
    }
    if(refs.size()<2)throw std::runtime_error("empty trajectory");
    for(int j=0;j<16;++j)if(std::abs(refs.front().dq[j])>.05||std::abs(refs.back().dq[j])>.05)
        throw std::runtime_error("trajectory endpoint velocity must be stationary");
    return refs;
}
inline double smooth(double u){u=std::clamp(u,0.,1.);return u*u*u*(10+u*(-15+6*u));}
inline Joints interpolate(const Joints& a,const Joints& b,double u){Joints q{};const auto h=smooth(u);for(int j=0;j<16;++j)q[j]=a[j]+h*(b[j]-a[j]);return q;}
inline double maxError(const Joints& a,const Joints& b){double e=0;for(int j=0;j<16;++j)e=std::max(e,std::abs(a[j]-b[j]));return e;}
class Servo {
    const Config& c_;Joints bias_{};Loads from_{{1,1,1,1}},to_{{1,1,1,1}};double changed_=0;
    double j10BiasRelief_=0;
    Joints pid70BiasDelta_{};
public:
    Joints kp{},kd{},bias{},predicted{},integralDelta{},integralLimit{},headroom{};
    Joints wireTorque{},wireKp{},wireKd{};
    std::array<bool,16> saturated{};
    bool diagnosticTorqueActive=false;
    std::array<const char*,16> integralState{};
    Loads load{{1,1,1,1}},supportAge{};
    explicit Servo(const Config& c):c_(c){}
    double j2LiftBiasDelta()const{return pid70BiasDelta_[pid70J2Axis];}
    double j6LiftBiasDelta()const{return pid70BiasDelta_[pid70J6Axis];}
    double j14LiftBiasDelta()const{return pid70BiasDelta_[pid70J14Axis];}
    void resetAxis(int j) {
        bias_[j]=bias[j]=integralDelta[j]=0;
        if constexpr(r5Backend) {
            if(j==j10Axis)j10BiasRelief_=0;
            pid70BiasDelta_[j]=0;
        }
    }
    Frames update(const Reference& ref,const Replies& feedback,double dt,double time,double enable,
                  const JointMask& released={},const Joints& rigidity=fullRigidity(),const JointMask* feedbackFresh=nullptr,
                  J10TrialPhase j10Phase=J10TrialPhase::Inactive,Pid70Control pid70={},SingleSwingControl singleSwing={}) {
        if(singleSwing.active&&(!r5Backend||pid70.trial!=Pid70Trial::Baseline||c_.j10Trial!=J10Trial::Off))
            throw SafetyFault("single-swing P003 gains cannot combine with PID70/J10 trials or the R4 backend");
        diagnosticTorqueActive=false; // Revision 6 global host-PD torque mode is retired.
        if(ref.load!=to_){from_=load;to_=ref.load;changed_=time;}
        const double w=smooth((time-changed_)/c_.blend);
        for(int l=0;l<4;++l) {
            load[l]=from_[l]+w*(to_[l]-from_[l]);
            supportAge[l]=ref.load[l]>=.999&&load[l]>=.999?supportAge[l]+dt:0;
        }
        const Joints q=modelPosition(feedback,c_);Frames f{};
        for(int j=0;j<16;++j) {
            const double budget=c_.budget[j];saturated[j]=false;
            if(released[j]) {
                // Stay in FOC for communication/health feedback, but apply no
                // commanded torque, damping, position gain, or learned load.
                resetAxis(j);kp[j]=kd[j]=predicted[j]=0;
                integralLimit[j]=std::min(c_.integralLimit,.6*budget);headroom[j]=budget;
                integralState[j]="manual_release";
                wireTorque[j]=wireKp[j]=wireKd[j]=0;
                f[j]=command(c_.ids[j],0,0,0,0,0);continue;
            }
            if(!std::isfinite(rigidity[j])||rigidity[j]<0||rigidity[j]>1)
                throw SafetyFault("invalid joint rigidity scale");
            const double axisEnable=enable*rigidity[j];
            double swingKp=c_.swingKp[j],biasRelief=0.;
            if constexpr(r5Backend) {
                if(singleSwing.active&&j%4==1)swingKp=30.;
                if(j==pid70J2Axis||j==pid70J6Axis||j==pid70J14Axis) {
                    const auto trialJoint=pid70Joint(pid70.trial,j);
                    if(j==pid70J6Axis&&pid70.trial==Pid70Trial::J6Kp28)swingKp=28.;
                    double& delta=pid70BiasDelta_[j];
                    if(!pid70.holdBias) {
                        const double direction=trialJoint.liftDirection;
                        const double desired=j==trialJoint.axis&&trialJoint.reliefLimit>0.&&pid70.raising&&ref.swing==j/4&&
                            ref.load[j/4]<.999&&direction*ref.q[j]>0.&&direction*ref.dq[j]>=-1e-9
                            ? direction*std::min(trialJoint.reliefLimit,
                                trialJoint.reliefFraction*std::max(0.,-direction*bias_[j])) : 0.;
                        const double step=c_.integralSlew*dt;
                        delta+=std::clamp(desired-delta,-step,step);
                    }
                    biasRelief=delta;
                }
                if(j==j10Axis&&c_.j10Trial==J10Trial::Kp30&&j10Phase!=J10TrialPhase::Inactive)
                    swingKp=30;
                if(j==j10Axis&&c_.j10Trial==J10Trial::Bias75) {
                    // Adjust only the applied bias. Keep its learned support value available for landing.
                    if(j10Phase!=J10TrialPhase::FaultHold) {
                        const double desired=j10Phase==J10TrialPhase::Raising&&ref.q[j]>0&&ref.dq[j]>=-1e-9
                            ? .25*std::max(0.,-bias_[j]) : 0.;
                        const double step=c_.integralSlew*dt;
                        j10BiasRelief_+=std::clamp(desired-j10BiasRelief_,-step,step);
                    }
                    biasRelief=j10BiasRelief_;
                }
            }
            kp[j]=axisEnable*(load[j/4]*c_.stanceKp[j]+(1-load[j/4])*swingKp);
            kd[j]=axisEnable*(load[j/4]*c_.stanceKd[j]+(1-load[j/4])*c_.swingKd[j]);
            const double error=ref.q[j]-q[j];
            const double dq=c_.sign[j]*feedback[j].speedRadS;
            const double base=kp[j]*error+kd[j]*(ref.dq[j]-dq)+ref.tau[j];
            // Keep the learned support torque continuous during swing/transfer,
            // but never learn swing tracking errors into the support memory.
            integralDelta[j]=0;integralLimit[j]=std::min(c_.integralLimit,.6*budget);
            const char* reason="integrating";
            if(feedbackFresh&&!(*feedbackFresh)[j])reason="feedback_stale";
            else if(axisEnable<.999)reason="enable_freeze";
            else if(ref.load[j/4]<.999)reason="swing_freeze";
            else if(biasRelief!=0)reason="trial_restore_freeze";
            else if(supportAge[j/4]<c_.integralSettle)reason="transfer_freeze";
            else if(std::abs(ref.dq[j])>c_.integralRefSpeed||std::abs(ref.dq[j]-dq)>c_.integralVelocityError)reason="dynamic_freeze";
            else if(std::abs(error)>c_.integralErrorLimit)reason="error_freeze";
            else if(std::abs(error)<=c_.deadband)reason="deadband";
            else {
                const double effective=error-std::copysign(c_.deadband,error);
                const double delta=std::clamp(kp[j]*c_.integral*effective*dt,-c_.integralSlew*dt,c_.integralSlew*dt);
                const double candidate=std::clamp(bias_[j]+delta,-integralLimit[j],integralLimit[j]);
                const double oldTotal=base+axisEnable*bias_[j],newTotal=base+axisEnable*candidate;
                // Prevent further windup near the budget while allowing unwinding.
                if(std::abs(newTotal)>(1-c_.integralHeadroom)*budget&&std::abs(newTotal)>std::abs(oldTotal))reason="headroom_freeze";
                else {integralDelta[j]=candidate-bias_[j];bias_[j]=candidate;if(std::abs(candidate)>=integralLimit[j]-1e-12)reason="integral_limit";}
            }
            integralState[j]=reason;bias[j]=axisEnable*(bias_[j]+biasRelief);
            predicted[j]=base+bias[j];headroom[j]=budget-std::abs(predicted[j]);
            if(!std::isfinite(predicted[j]))
                throw SafetyFault(label(j,c_.ids[j])+": nonfinite PD+load+feedforward demand");
            if(std::abs(predicted[j])>budget)
                throw SafetyFault(label(j,c_.ids[j])+": predicted PD+load+feedforward exceeds torque budget");
            wireTorque[j]=ref.tau[j]+bias[j];wireKp[j]=kp[j];wireKd[j]=kd[j];
            f[j]=command(c_.ids[j],c_.zero[j]+c_.sign[j]*ref.q[j],c_.sign[j]*ref.dq[j],kp[j],kd[j],c_.sign[j]*wireTorque[j]);
        }
        return f;
    }
};
} // namespace r4
