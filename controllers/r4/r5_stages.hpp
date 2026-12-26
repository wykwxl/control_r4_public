// 功能与用途：定义R5分段等待点和一次性继续许可，校验轨迹边界及会话、运行、步骤身份。
#pragma once
#include "support.hpp"

namespace r4 {
inline constexpr int r5StageRevision=1;
inline constexpr int r5FreeStageRevision=1;
inline constexpr int r5FreeV3Revision=1;
inline constexpr int r5SingleSwingRevision=1;
inline constexpr int r5Pid70TrialRevision=5;
inline constexpr int r5StageLeftRearLeg=2;
enum class StageGate {None,Ready,BeforeLift,Landed,Complete,BipedReady,BipedLanded,FreeReady,FreeLanded,SingleSwingReady,SingleSwingLanded};
inline const char* stageGateName(StageGate gate) {
    switch(gate) {
    case StageGate::Ready:return "ready_for_body";
    case StageGate::BeforeLift:return "body_done_before_lift";
    case StageGate::Landed:return "landed_before_body";
    case StageGate::Complete:return "complete";
    case StageGate::BipedReady:return "ready_for_group";
    case StageGate::BipedLanded:return "landed_before_group";
    case StageGate::FreeReady:return "ready_for_swing";
    case StageGate::FreeLanded:return "landed_before_swing";
    case StageGate::SingleSwingReady:return "ready_for_swing";
    case StageGate::SingleSwingLanded:return "landed_before_swing";
    default:return "none";
    }
}
inline bool hasStageMarkers(const std::vector<Reference>& refs) {
    return std::any_of(refs.begin(),refs.end(),[](const Reference& r){
        return r.phase.rfind("R5_STAGE_",0)==0||r.phase.rfind("R5_BIPED_",0)==0;
    });
}
struct R5StagePlan {
    std::vector<StageGate> after;
};
inline R5StagePlan r5StagePlan(const std::vector<Reference>& refs,const Config& c,int steps,bool leftRear=false,
                                     const std::string& freeStarts={},bool singleSwing=false,bool freeV3=false,
                                     const std::string& translation={}) {
    if(!r5Backend||!c.supportGate||steps<1)throw std::runtime_error("R5 staged forward mode requires R5 backend and enabled support gates");
    if(leftRear&&steps!=1)throw std::runtime_error("left-rear trial requires one staged swing");
    const bool freePlan=!freeStarts.empty();
    const bool multiple=!translation.empty();
    if(multiple&&(!freeV3||(translation!="forward"&&translation!="backward")||
       (freeStarts.size()!=2&&freeStarts.size()!=4)||(translation=="backward"&&freeStarts.front()!='3')))
        throw std::runtime_error("expected 2/4 independent V3 translation cycles");
    if(freeV3&&(!freePlan||!freeV3ConfigReady(c)||
       (!multiple&&freeStarts.size()!=1&&freeStarts.size()!=3&&freeStarts.size()!=6)||
       (freeStarts.size()==3&&freeStarts!="000")||
       (freeStarts.size()==6&&freeStarts!="000000"&&freeStarts!="222222")||
       freeStarts.find_first_not_of(freeStarts.front())!=std::string::npos))
        throw std::runtime_error("V3 requires a permitted full-round sequence and compatible task gains");
    if(singleSwing&&(steps!=4||leftRear||freePlan||!singleSwingConfigReady(c)))
        throw std::runtime_error("single-swing requires four fixed-order swings and compatible P002/P003 configuration");
    if(freePlan&&(leftRear||freeStarts.size()>64||steps!=4*static_cast<int>(freeStarts.size())||
                  freeStarts.find_first_not_of("0123")!=std::string::npos))
        throw std::runtime_error("free stages require 1..64 full four-leg rounds with explicit start legs");
    struct Group {std::string phase;int leg;std::size_t first,last;};
    std::vector<Group> groups;
    for(std::size_t i=0;i<refs.size();++i) {
        const auto& r=refs[i];
        for(double tau:r.tau)if(tau!=0)throw std::runtime_error("staged references must not import simulator torque");
        if(freeV3)for(int j=0;j<16;++j) {
            const double expected=i?(r.q[j]-refs[i-1].q[j])*100.:0.;
            if(!std::isfinite(expected)||std::abs(expected-r.dq[j])>1e-7)
                throw std::runtime_error("V3 velocity disagrees with the 100 Hz position increment");
        }
        const double cap=freeV3?90.:((freePlan||singleSwing)?80.:100.);
        if(largestSpeed(r.dq)>cap*deg+1e-7)throw std::runtime_error("staged reference exceeds profile speed cap");
        const bool swing=r.phase=="lift"||r.phase=="travel"||r.phase=="lower"||r.phase=="touchdown";
        if(!swing&&!allSupport(r.load))throw std::runtime_error("staged body/settling references require all planned supports");
        if(groups.empty()||r.phase!=groups.back().phase||r.swing!=groups.back().leg)
            groups.push_back({r.phase,r.swing,i,i});
        else groups.back().last=i;
    }
    R5StagePlan plan;plan.after.resize(refs.size(),StageGate::None);
    std::size_t cursor=0;
    auto consume=[&](const std::string& phase,int leg) {
        if(cursor>=groups.size()||groups[cursor].phase!=phase||groups[cursor].leg!=leg)
            throw std::runtime_error("staged phase/leg order mismatch at group "+std::to_string(cursor));
        return groups[cursor++];
    };
    auto marker=[&](const Group& g,StageGate kind) {
        if(g.last-g.first<2)throw std::runtime_error("staged marker needs stationary samples");
        for(std::size_t i=g.first;i<=g.last;++i)if(!allSupport(refs[i].load))
            throw std::runtime_error("staged hold requires four planned supports");
        const auto& a=refs[g.last-1];const auto& b=refs[g.last];
        if(largestSpeed(a.dq)>1e-10||largestSpeed(b.dq)>1e-10||maxError(a.q,b.q)>1e-10)
            throw std::runtime_error("staged endpoint must actually be stationary");
        if(g.last+1<refs.size()&&(maxError(b.q,refs[g.last+1].q)>c.gateStep||largestSpeed(refs[g.last+1].dq)>c.gateRefSpeed))
            throw std::runtime_error("staged continuation position discontinuity");
        plan.after[g.last]=kind;
    };
    consume("startup",-1);consume("settle",-1);
    const char* readyPhase=multiple?(translation=="forward"?"R5_STAGE_V3_W_READY":"R5_STAGE_V3_S_READY"):
                            freeV3?"R5_STAGE_V3_READY":freePlan?"R5_STAGE_FREE_READY":"R5_STAGE_READY";
    marker(consume(readyPhase,-1),
           freePlan?StageGate::FreeReady:singleSwing?StageGate::SingleSwingReady:StageGate::Ready);
    constexpr int order[4]={0,3,1,2};
    for(int n=0;n<steps;++n) {
        int leg=leftRear?r5StageLeftRearLeg:order[n%4];
        if(freePlan) {
            const auto start=std::find(order,order+4,freeStarts[n/4]-'0');
            leg=order[(start-order+n)%4];
        } else if(!singleSwing) {
            consume("body_shift",-1);consume("body_settle",-1);
            marker(consume("R5_STAGE_BEFORE_LIFT",leg),StageGate::BeforeLift);
        }
        for(const char* phase:{"lift","travel","lower","touchdown"}) {
            const auto g=consume(phase,leg);
            for(std::size_t i=g.first;i<=g.last;++i)for(int l=0;l<4;++l)
                if(refs[i].load[l]!=(l==leg?0.:1.))throw std::runtime_error("staged swing support mask mismatch");
        }
        if(singleSwing) {
            const double direction=(leg==0||leg==2)?1.:-1.;double peak=0.;
            for(const auto& r:refs)if(r.swing==leg&&r.load[leg]==0.)
                peak=std::max(peak,direction*r.q[4*leg+1]);
            if(peak<(69.5-.51)*deg||peak>(69.5+1e-6)*deg)
                throw std::runtime_error("single-swing needs the signed 70 degree reference for all four lift joints");
        }
        const auto settle=consume("R5_STAGE_LANDING_SETTLE",leg);
        for(std::size_t i=settle.first;i<=settle.last;++i)if(!allSupport(refs[i].load))
            throw std::runtime_error("landing settlement requires planned all-support gains");
        marker(consume(freeV3?"R5_STAGE_V3_LANDED":freePlan?"R5_STAGE_FREE_LANDED":"R5_STAGE_LANDED",leg),
               n+1==steps?StageGate::None:freePlan?StageGate::FreeLanded:
               singleSwing?StageGate::SingleSwingLanded:StageGate::Landed);
    }
    const auto last=consume("done",-1);
    if(cursor!=groups.size()||last.last+1!=refs.size())throw std::runtime_error("staged reference has unexpected tail");
    marker(last,StageGate::Complete);
    return plan;
}

inline bool pid70TrialConfigReady(const Config& c,Pid70Trial trial) {
    if(trial==Pid70Trial::ThreeLegBias||trial==Pid70Trial::ThreeLegBias35)
        return pid70TrialConfigReady(c,Pid70Trial::FrontBias75)&&c.swingKp[pid70J14Axis]==25.&&c.swingKd[pid70J14Axis]==.4;
    if(trial==Pid70Trial::FrontBias75)
        return pid70TrialConfigReady(c,Pid70Trial::J2Bias75)&&pid70TrialConfigReady(c,Pid70Trial::J6Bias75);
    const int axis=pid70Joint(trial).axis;
    return r5Backend&&c.j10Trial==J10Trial::Off&&c.swingKp[axis]==25.&&c.swingKd[axis]==.4;
}

inline void validatePid70JointReference(const std::vector<Reference>& refs,const Config& c,const Pid70Joint& joint) {
    double peak=0.;
    int lowerSamples=0;
    for(const auto& reference:refs) {
        if(reference.swing!=joint.axis/4||reference.load[joint.axis/4]!=0.)continue;
        peak=std::max(peak,joint.liftDirection*reference.q[joint.axis]);
        if(reference.phase=="lower")++lowerSamples;
    }
    if(peak<(69.5-.51)*deg||peak>(69.5+1e-6)*deg)
        throw std::runtime_error("PID70 trial needs the signed 70 degree forward reference for its selected leg");
    const double maxRelief=std::min(joint.reliefLimit,
        joint.reliefFraction*std::min(c.integralLimit,.6*c.budget[joint.axis]));
    if(lowerSamples*.01*c.integralSlew<maxRelief)
        throw std::runtime_error("PID70 lowering interval is too short to restore the selected support bias");
}

inline void validatePid70Reference(const std::vector<Reference>& refs,const Config& c,Pid70Trial trial) {
    if(trial==Pid70Trial::ThreeLegBias35) {
        for(int axis:{pid70J2Axis,pid70J6Axis,pid70J14Axis})
            validatePid70JointReference(refs,c,pid70Joint(trial,axis));
        return;
    }
    if(trial==Pid70Trial::ThreeLegBias) {
        validatePid70Reference(refs,c,Pid70Trial::FrontBias75);
        validatePid70JointReference(refs,c,pid70Joint(trial,pid70J14Axis));
        return;
    }
    if(trial==Pid70Trial::FrontBias75) {
        validatePid70Reference(refs,c,Pid70Trial::J2Bias75);
        validatePid70Reference(refs,c,Pid70Trial::J6Bias75);
        return;
    }
    validatePid70JointReference(refs,c,pid70Joint(trial));
}

// One continuation per gate, bound to this process session and staged run.
// Cancel does not issue STOP or move joints; the caller retains hold/fault semantics.
struct R5StageRun {
    bool mode=false,active=false,waiting=false,cancelled=false,biped=false,leftRear=false,freePlan=false,singleSwing=false,freeV3=false;
    Pid70Trial pid70Trial=Pid70Trial::Baseline;
    unsigned long long run=0,gate=0;
    StageGate kind=StageGate::None;
    void arm(bool pairs=false,bool rear=false,bool free=false,Pid70Trial trial=Pid70Trial::Baseline,bool single=false,bool v3=false){
        if(v3&&(!free||single||pairs||rear||trial!=Pid70Trial::Baseline))
            throw std::runtime_error("V3 gains require the dedicated free profile");
        freeV3=v3;
        if(single&&(pairs||rear||free||trial!=Pid70Trial::Baseline))
            throw std::runtime_error("independent stage identity cannot combine with another profile or PID70 trial");
        mode=active=true;waiting=cancelled=false;biped=pairs;leftRear=rear;freePlan=free;pid70Trial=trial;singleSwing=single;
        kind=StageGate::None;gate=0;++run;
    }
    void cancel(){if(mode&&active){active=waiting=false;cancelled=true;}}
    void clear(){
        mode=active=waiting=cancelled=biped=leftRear=freePlan=singleSwing=freeV3=false;pid70Trial=Pid70Trial::Baseline;
        kind=StageGate::None;gate=0;
    }
    void enter(StageGate next){kind=next;++gate;waiting=next!=StageGate::Complete;active=waiting;}
    bool accept(unsigned long long requestedRun,unsigned long long requestedGate,bool ready,bool pairs=false,bool free=false,bool single=false) {
        if(!active||!waiting||cancelled||!ready||biped!=pairs||freePlan!=free||singleSwing!=single||run!=requestedRun||gate!=requestedGate)return false;
        waiting=false;return true;
    }
};
} // namespace r4
