// 功能与用途：校验双足分组轨迹和等待边界，计算组别进度并隔离单足与双足的继续许可。
#pragma once
#include "r5_stages.hpp"
#include <array>

namespace r4 {
inline constexpr int r5BipedStageRevision=3;
inline constexpr std::size_t r5BipedHomeFrames=300,r5BipedHalfFrames=350;
enum class R5BipedTiming {Legacy,G2,Turn30Left,Turn30Right};
inline bool turn30(R5BipedTiming t){
    return t==R5BipedTiming::Turn30Left||t==R5BipedTiming::Turn30Right;
}
inline const char* bipedTimingName(R5BipedTiming t){
    return t==R5BipedTiming::Turn30Left?"turn30_left":t==R5BipedTiming::Turn30Right?"turn30_right":
           t==R5BipedTiming::G2?"g2":"legacy";
}
inline constexpr std::size_t r5BipedFrames(R5BipedTiming timing) {
    return timing==R5BipedTiming::G2?450:r5BipedHalfFrames;
}
inline int r5BipedCycles(std::size_t rows,R5BipedTiming timing=R5BipedTiming::Legacy) {
    const auto cycleFrames=2*r5BipedFrames(timing);
    if(rows<r5BipedHomeFrames||(rows-r5BipedHomeFrames)%cycleFrames)
        throw std::runtime_error("biped reference needs HOME 300 plus complete cycles of the selected timing");
    const auto count=(rows-r5BipedHomeFrames)/cycleFrames;
    if(turn30(timing)){
        if(count!=1)throw std::runtime_error("turn30 requires exactly one cycle");
        return 1;
    }
    if(count!=2&&count!=4&&count!=8)throw std::runtime_error("biped cycles must be 2, 4 or 8");
    return static_cast<int>(count);
}
inline int r5BipedGroup(std::size_t sourceIndex,R5BipedTiming timing=R5BipedTiming::Legacy) {
    if(sourceIndex<r5BipedHomeFrames)return -1;
    int group=static_cast<int>(((sourceIndex-r5BipedHomeFrames)/r5BipedFrames(timing))%2);
    return timing==R5BipedTiming::Turn30Left?1-group:group;
}
inline const char* r5BipedGroupName(int group){return group==0?"A":group==1?"B":"";}
inline int r5BipedCompletedGroups(std::size_t sourceIndex,R5BipedTiming timing=R5BipedTiming::Legacy) {
    return sourceIndex<r5BipedHomeFrames?0:static_cast<int>((sourceIndex+1-r5BipedHomeFrames)/r5BipedFrames(timing));
}
inline std::string r5BipedPhase(std::size_t index,R5BipedTiming timing=R5BipedTiming::Legacy) {
    if(turn30(timing)){
        std::string prefix=timing==R5BipedTiming::Turn30Left?"R5_BIPED_TURN30_LEFT_":"R5_BIPED_TURN30_RIGHT_";
        if(index<300)return prefix+"HOME";
        const auto i=(index-300)%350;
        return prefix+r5BipedGroupName(r5BipedGroup(index,timing))+
            (i<96?"_LIFT":i<239?"_SWEEP":i<334?"_LOWER":"_HOLD");
    }
    if(index<r5BipedHomeFrames)return "R5_BIPED_HOME_REFERENCE";
    const auto local=(index-r5BipedHomeFrames)%r5BipedFrames(timing);
    const bool a=r5BipedGroup(index,timing)==0;
    const std::string group=a?"A":"B",opposite=a?"B":"A";
    if(timing==R5BipedTiming::G2) {
        const char* phase=local<150?"LIFT":local<200?"LIFT_ADVANCE":local<250?"PEAK_HOLD_ADVANCE":
                          local<300?"LOWER_ADVANCE":local<430?"LOWER":"CONTACT_HOLD";
        return "R5_BIPED_G2_"+group+'_'+phase;
    }
    return "R5_BIPED_"+(local<103?group+"_LIFT":local<168?group+"_ADVANCE_AND_"+opposite+"_SUPPORT_PUSH":
                         local<335?group+"_LOWER":a?"A_CONTACT_HOLD":"FINAL_HOLD");
}
inline Loads r5BipedSupport(std::size_t index,R5BipedTiming timing=R5BipedTiming::Legacy) {
    const std::size_t contact=turn30(timing)?334:timing==R5BipedTiming::G2?430:335;
    if(index<r5BipedHomeFrames||(index-r5BipedHomeFrames)%r5BipedFrames(timing)>=contact)return {{1,1,1,1}};
    return r5BipedGroup(index,timing)==0?Loads{{0,1,1,0}}:Loads{{1,0,0,1}};
}

struct R5BipedJ4Sample {
    double q;
    double dq;
};

inline R5BipedJ4Sample r5BipedG2J4Reference(std::size_t half,std::size_t sample,int leg) {
    struct Profile {
        double peakDeg,holdDeg;
        std::size_t firstFrame,peakFrame,holdFrame;
    };
    // FL, FR, RL, RR, matching embedded_sim/r5/biped/g2_cache.py.
    static constexpr std::array<Profile,4> profiles{{
        {-6.5, -3.6, 236, 301, 331},
        {8., 4., 234, 298, 329},
        {-7.5, -4., 236, 299, 330},
        {3., 1.5, 236, 300, 330},
    }};
    const auto& profile=profiles[leg];
    const std::size_t firstHalf=(leg==1||leg==2)?1:0;
    const double hold=profile.holdDeg*deg;
    const double previous=half>firstHalf?hold:0.;
    if(half%2!=firstHalf||sample<profile.firstFrame)return {previous,0.};
    if(sample>=profile.holdFrame)return {hold,0.};

    const auto quintic=[sample](double from,double to,std::size_t first,std::size_t last) {
        const double u=static_cast<double>(sample-first)/(last-first);
        const double w=1.-u,delta=to-from;
        return R5BipedJ4Sample{from+delta*u*u*u*(10.+u*(-15.+6.*u)),
                               delta*30.*u*u*w*w/((last-first)*.01)};
    };
    const double peak=profile.peakDeg*deg;
    if(sample<profile.peakFrame)return quintic(previous,peak,profile.firstFrame,profile.peakFrame);
    return quintic(peak,hold,profile.peakFrame,profile.holdFrame);
}

// V2 research profile. Reject mismatches without modifying the live calibration.
inline const char* turn30Mismatch(const Config& c) {
    if(!r5Backend||c.rate!=100.||!c.supportGate||c.j10Trial!=J10Trial::Off)
        return "R5 / 100 Hz / support gate / J10 off";
    for(int j=0;j<16;++j){
        if(c.stanceKp[j]!=60.||c.stanceKd[j]!=1.2)return "stance PD";
        if(c.swingKp[j]!=(j%4==1?25.:20.)||c.swingKd[j]!=.4)return "swing PD";
        if(c.budget[j]!=20.)return "torque_budget_nm";
    }
    if(c.blend!=.5||c.integral!=.5||c.deadband!=.1*deg||c.integralLimit!=6.||
       c.integralSlew!=2.||c.integralErrorLimit!=10*deg||c.integralRefSpeed!=5*deg||
       c.integralVelocityError!=5*deg||c.integralSettle!=.15||c.integralHeadroom!=.15)
        return "support blend or bounded compensation";
    if(c.gateError!=5*deg)return "support_gate_error_deg";
    if(c.gateSpeed!=2*deg||c.gateRefSpeed!=deg||c.gateStep!=.1*deg||c.gateMin!=.5||
       c.gateDwell!=.3||c.gateTimeout!=10.||c.gateHeadroom!=.15)return "support gate settings";
    return nullptr;
}
inline constexpr double turn30PermitSeconds=8.;
// Independent analytic check of the released turn. No arbitrary trajectories.
inline void verifyTurn30(const Reference& r,std::size_t i,R5BipedTiming timing){
    if(i<300)return; // checked by the common HOME contract
    struct Value{double q,d;};
    auto ramp=[](double t,double duration,bool shaped=false)->Value{
        const double u=std::clamp(t/duration,0.,1.),v=1-u,w=u*v;
        return {smooth(u)+(shaped?w*w*w:0.),w*w*(30.+(shaped?3.*(1.-2.*u):0.))/duration};
    };
    const bool left=timing==R5BipedTiming::Turn30Left,second=i>=650;
    const double t=((i-300)%350)*.01;
    const auto sweep=ramp(t-.96,1.43,true),lift=ramp(std::min(t,3.34-t),1.67);
    const auto a=ramp(t-1.85,.64),b=ramp(t-2.92,.42);
    for(int l=0;l<4;++l){
        const bool first=(l==0||l==3)!=left,up=first!=second;
        const double side=l%2?-1.:1.;
        constexpr double leftLift[]={53.,55.9,53.4,52.9};
        constexpr double rightLift[]={53.,56.45,56.05,51.2};
        const double height=left?leftLift[l]:rightLift[l];
        const double hip=(left?40.75:-42.)*(first?1.:-1.)*(1.+side*(left?-.01:-.005));
        const double x=hip*(second?1.-sweep.q:sweep.q),dx=hip*(second?-sweep.d:sweep.d);
        const double coupling=left?-.58:-.60;
        const double q[]={x,up?height*side*lift.q:0.,coupling*x,up?-4.*side*a.q*(1.-b.q):0.};
        const double dq[]={dx,up?height*side*lift.d*(t>1.67?-1.:1.):0.,coupling*dx,
                             up?-4.*side*(a.d*(1.-b.q)-a.q*b.d):0.};
        for(int k=0;k<4;k++){
            const int j=4*l+k;
            if(std::abs(r.q[j]-deg*q[k])>1e-9||std::abs(r.dq[j]-deg*dq[k])>1e-9)
                throw std::runtime_error("turn30 q/dq mismatch at "+std::to_string(i)+" J"+std::to_string(j+1));
        }
    }
}
inline R5StagePlan r5BipedStagePlan(const std::vector<Reference>& refs,const Config& c,int cycles,
                                   R5BipedTiming timing=R5BipedTiming::Legacy) {
    if(!r5Backend||!c.supportGate||cycles!=r5BipedCycles(refs.size(),timing))
        throw std::runtime_error("biped stages require R5, support gates and matching complete cycles");
    const bool g2=timing==R5BipedTiming::G2;
    if(turn30(timing)){
        if(auto mismatch=turn30Mismatch(c))
            throw std::runtime_error(std::string("turn30 V2 P002 mismatch: ")+mismatch);
    }
    const auto halfFrames=r5BipedFrames(timing);
    R5StagePlan plan;plan.after.resize(refs.size(),StageGate::None);
    for(std::size_t i=0;i<refs.size();++i) {
        const auto& r=refs[i];
        if(!std::isfinite(r.t)||std::abs(r.t-i*.01)>1e-7||r.swing!=-1||
           r.phase!=r5BipedPhase(i,timing)||r.load!=r5BipedSupport(i,timing))
            throw std::runtime_error("biped phase/time/group/support contract mismatch at source index "+std::to_string(i));
        for(int j=0;j<16;++j) {
            if(!std::isfinite(r.q[j])||!std::isfinite(r.dq[j])||r.tau[j]!=0||
               std::abs(r.dq[j])>100*deg+1e-7)
                throw std::runtime_error("invalid biped q/dq or imported simulator torque");
            if(i<r5BipedHomeFrames&&(r.q[j]!=0||r.dq[j]!=0))
                throw std::runtime_error("biped HOME reference must remain zero");
            if(turn30(timing))continue; // J1..J4 checked below, including velocities
            if(!g2&&j%4==3&&(r.q[j]!=0||r.dq[j]!=0))
                throw std::runtime_error("biped J4 must retain calibrated HOME reference");
            if(j%4==2&&(std::abs(r.q[j]+.9*r.q[j-2])>1e-9||std::abs(r.dq[j]+.9*r.dq[j-2])>1e-9))
                throw std::runtime_error("biped J1/J3 coupling changed");
            if(g2&&std::abs(r.q[j])>(j%4==1?60:90)*deg+1e-9)
                throw std::runtime_error("G2 reference position exceeds the admitted range");
        }
        if(turn30(timing))verifyTurn30(r,i,timing);
        if(g2&&i>=r5BipedHomeFrames) {
            const auto half=(i-r5BipedHomeFrames)/halfFrames;
            const auto local=(i-r5BipedHomeFrames)%halfFrames;
            for(int leg=0;leg<4;++leg) {
                const auto j4=r5BipedG2J4Reference(half,local,leg);
                const int axis=4*leg+3;
                if(std::abs(r.q[axis]-j4.q)>1e-9||std::abs(r.dq[axis]-j4.dq)>1e-9)
                    throw std::runtime_error("G2 J4 reference mismatch at source index "+std::to_string(i)+
                                             " axis J"+std::to_string(axis+1));
                if(local>=200&&local<250) {
                    const double q=r.load[leg]==0?(leg%2?-60:60)*deg:0.;
                    if(std::abs(r.q[4*leg+1]-q)>1e-9||std::abs(r.dq[4*leg+1])>1e-10)
                        throw std::runtime_error("G2 J2 peak hold must retain the selected 60-degree reference");
                }
            }
        }
        const bool homeEnd=i+1==r5BipedHomeFrames;
        const bool halfEnd=i>=r5BipedHomeFrames&&(i+1-r5BipedHomeFrames)%halfFrames==0;
        if(!homeEnd&&!halfEnd)continue;
        const auto& previous=refs[i-1];
        if(!allSupport(previous.load)||!allSupport(r.load)||largestSpeed(previous.dq)>1e-10||
           largestSpeed(r.dq)>1e-10||maxError(previous.q,r.q)>1e-10)
            throw std::runtime_error("biped gate must be an actually stationary all-support endpoint");
        if(g2&&halfEnd) {
            for(int leg=0;leg<4;++leg) {
                const bool swing=(leg==0||leg==3)==(r5BipedGroup(i,timing)==0);
                const double q=(leg%2?1:-1)*(swing?25:-3)*deg;
                if(std::abs(r.q[4*leg]-q)>1e-9||std::abs(r.q[4*leg+1])>1e-10)
                    throw std::runtime_error("G2 gate must retain the original 25-degree swing and 3-degree support endpoints");
            }
        }
        if(i+1<refs.size()&&(maxError(r.q,refs[i+1].q)>c.gateStep||largestSpeed(refs[i+1].dq)>c.gateRefSpeed))
            throw std::runtime_error("biped continuation position/speed discontinuity");
        plan.after[i]=i+1==refs.size()?StageGate::Complete:homeEnd?StageGate::BipedReady:StageGate::BipedLanded;
    }
    return plan;
}
inline R5StagePlan r5TranslationPlan(const std::vector<Reference>& loaded,const SupportPlan& support,
                                     const std::string& once,const Config& c,int cycles=1){
    R5StagePlan stages;
    // One HOME prefix, two diagonal support gates per cycle and one final hold.
    if((cycles!=1&&cycles!=2&&cycles!=4)||(once!="forward"&&once!="backward")||
       turn30Mismatch(c)||loaded.size()!=301u+700u*cycles||support.after.size()!=loaded.size()||
       hasStageMarkers(loaded)||support.initial||
       loaded.back().phase!="COMPLETE_HOLD"||support.after.back()!=2)
        throw std::runtime_error("expected matching complete R5_2-1 translation cycles");
    stages.after.resize(loaded.size(),StageGate::None);
    const std::string prefix="TELEOP_"+once+"/";
    int boundaries=0;
    for(std::size_t i=0;i<loaded.size();++i){
        const auto& row=loaded[i];
        if(std::abs(row.t-.01*i)>1e-7||row.swing!=-1||
           (i<300&&row.phase!="HOME_REFERENCE")||
           (i>=300&&i+1<loaded.size()&&row.phase.rfind(prefix,0)!=0))
            throw std::runtime_error("R5_2-1 direction mismatch");
        for(int j=0;j<16;++j){
            if(row.tau[j]!=0||(i<300&&(row.q[j]!=0||row.dq[j]!=0))||
               (j%4==3&&(std::abs(row.q[j])>1e-11||std::abs(row.dq[j])>1e-11))||
               (j%4==2&&(std::abs(row.q[j]+.9*row.q[j-2])>1e-9||std::abs(row.dq[j]+.9*row.dq[j-2])>1e-9)))
                throw std::runtime_error("R5_2-1 translation reference mismatch");
        }
        if(support.after[i]==1){
            // The first unloaded sample must belong to the next 3.5 s half.
            if(i+1<300||(i+1-300)/350!=static_cast<std::size_t>(boundaries))
                throw std::runtime_error("unexpected diagonal support boundary in translation");
            stages.after[i]=++boundaries==1?StageGate::BipedReady:StageGate::BipedLanded;
        }
    }
    if(boundaries!=2*cycles)throw std::runtime_error("expected two diagonal support boundaries per cycle");
    stages.after.back()=StageGate::Complete;
    return stages;
}
} // namespace r4
