// 功能与用途：识别计划支撑边界并计算关节误差、速度和力矩余量的停稳放行条件。
#pragma once
#include "control.hpp"

namespace r4 {
inline constexpr int supportControlRevision=8;
inline bool allSupport(const Loads& load) {
    return std::all_of(load.begin(),load.end(),[](double x){return x>=.999;});
}
inline double largestSpeed(const Joints& dq) {
    double out=0;for(double x:dq)out=std::max(out,std::abs(x));return out;
}
struct SupportPlan {
    // 1: before unloading; 2: completion. Only inserted cycles are paused.
    std::vector<unsigned char> after;
    bool initial=false;
};
inline SupportPlan supportPlan(const std::vector<Reference>& refs,const Config& c,const std::string& version="") {
    SupportPlan plan;plan.after.resize(refs.size());
    if(version=="R4_2-1"&&!refs.empty()) {
        // C ramps its support bias through the moving PRELOAD. Wait only at
        // the previous stationary four-leg boundary, never midway through it.
        const double cycles=(refs.back().t-3)/8;
        if(!std::isfinite(cycles)||cycles<1||cycles>12||std::abs(cycles-std::round(cycles))>1e-7||
           refs.size()!=static_cast<std::size_t>(301+800*std::lround(cycles)))
            throw std::runtime_error("R4_2-1 needs HOME 3s plus 1..12 full 8s cycles");
        for(std::size_t i=0;i<refs.size();++i) {
            const auto& r=refs[i];Loads load{{1,1,1,1}};std::string phase;
            const bool final=i+1==refs.size();
            int local=-1;
            if(final)phase="ANTIFOLD_C_COMPLETE_HOLD";
            else if(i<300)phase="ANTIFOLD_C_HOME";
            else {
                const auto half=(i-300)/400;local=static_cast<int>((i-300)%400);
                const bool groupA=half%2==0;
                phase=std::string("ANTIFOLD_C_")+(local<50?"PRELOAD_":local<385?"SWING_":"LANDED_")+(groupA?"A":"B");
                if(local>=50&&local<385)for(int l=0;l<4;++l)if(groupA?(l==0||l==3):(l==1||l==2))load[l]=0;
            }
            if(r.phase!=phase||r.load!=load||std::abs(r.t-i*.01)>1e-7)
                throw std::runtime_error("R4_2-1 phase/support/time contract mismatch at source index "+std::to_string(i));
            if(c.supportGate&&local==0&&i>0) {
                const auto& previous=refs[i-1];
                if(!allSupport(previous.load)||largestSpeed(previous.dq)>c.gateRefSpeed||maxError(previous.q,r.q)>c.gateStep)
                    throw std::runtime_error("R4_2-1 PRELOAD needs a stationary all-support entry boundary");
                plan.after[i-1]=1;
            }
        }
        if(!allSupport(refs.back().load)||largestSpeed(refs.back().dq)>c.gateRefSpeed)
            throw std::runtime_error("R4_2-1 final hold must be stationary with four planned supports");
        if(c.supportGate)plan.after.back()=2;
        return plan;
    }
    if(!c.supportGate||refs.empty())return plan;
    if(!allSupport(refs.front().load)) {
        if(largestSpeed(refs.front().dq)>c.gateRefSpeed)
            throw std::runtime_error("support gate: initial reference must be near stationary");
        plan.initial=true;
    }
    for(std::size_t i=1;i<refs.size();++i) {
        bool unloading=false;
        for(int l=0;l<4;++l)unloading=unloading||(refs[i].load[l]<.999&&refs[i-1].load[l]>=.999);
        if(!unloading)continue;
        // Do not silently wait in mid-swing or discard a source sample.
        if(!allSupport(refs[i-1].load)||largestSpeed(refs[i-1].dq)>c.gateRefSpeed||maxError(refs[i-1].q,refs[i].q)>c.gateStep)
            throw std::runtime_error("support gate: no admissible all-support low-speed boundary before source index "+std::to_string(i));
        plan.after[i-1]=1;
    }
    if(!allSupport(refs.back().load)||largestSpeed(refs.back().dq)>c.gateRefSpeed)
        throw std::runtime_error("support gate: final reference must be near stationary with all legs scheduled for support");
    plan.after.back()=2;return plan;
}
struct SupportReadiness {
    double error=0,speed=0,minMargin=std::numeric_limits<double>::infinity();
    bool gainsReady=true,torqueReady=true;
    bool good(const Config& c)const {
        return gainsReady&&torqueReady&&error<=c.gateError&&speed<=c.gateSpeed;
    }
};
inline SupportReadiness supportReadiness(const Reference& target,const Replies& feedback,const Servo& servo,const Config& c) {
    SupportReadiness out;const auto q=modelPosition(feedback,c);
    for(int l=0;l<4;++l)if(target.load[l]<.999||servo.load[l]<.999||servo.supportAge[l]<c.integralSettle)out.gainsReady=false;
    for(int j=0;j<16;++j) {
        out.error=std::max(out.error,std::abs(target.q[j]-q[j]));
        out.speed=std::max(out.speed,std::abs(feedback[j].speedRadS));
        // Re-evaluate PD with the newest feedback, not just the last send's estimate.
        const double dq=c.sign[j]*feedback[j].speedRadS;
        const double predicted=servo.kp[j]*(target.q[j]-q[j])+servo.kd[j]*(target.dq[j]-dq)+target.tau[j]+servo.bias[j];
        const double used=std::max(std::abs(predicted),std::abs(feedback[j].torqueNm));
        const double margin=c.budget[j]-used;out.minMargin=std::min(out.minMargin,margin);
        if(margin<c.gateHeadroom*c.budget[j])out.torqueReady=false;
    }
    return out;
}
inline const char* supportReason(const SupportReadiness& s,const Config& c) {
    if(!s.gainsReady)return "gain_transfer";
    if(!s.torqueReady)return "torque_headroom";
    if(s.error>c.gateError)return "position_error";
    if(s.speed>c.gateSpeed)return "joint_speed";
    return "stable_dwell";
}
} // namespace r4
