// R5 全16轴启动圈数与会话跳变保护。保留历史文件名，供原构建入口使用。
#pragma once
#include "control.hpp"

namespace r4 {
// STOP measurements, absolute commands and feedback must all use the same
// branch. Commit to the session copy only after every joint is admissible.
class R5StartupTurns {
public:
    static constexpr int revision=3;
    static constexpr int j6=5;
    static constexpr double turn=2*im6014::pi;
    static constexpr double maxSpeed=.1, maxDrift=.5*deg;
    static constexpr double envelope(int j) {return (j%4==1?70.:90.)*deg;}
private:
    Joints stoppedRaw_{},lastRaw_{},savedZero_{},effectiveZero_{},startDeg_{};
    std::array<int,16> offsets_{};

    // Fixed R5 model envelope is independent of the optional operating bounds.
    // Confirmed mechanical limits may further restrict but never widen it.
    static bool admissible(const Config& c,int j,double angle) {
        if(!std::isfinite(angle)||std::abs(angle)>envelope(j))return false;
        if(!c.limitsValid&&!c.jointAngleLimits)return true;
        return std::isfinite(c.lower[j])&&std::isfinite(c.upper[j])&&
            c.lower[j]<c.upper[j]&&c.lower[j]<=0&&c.upper[j]>=0&&
            c.lower[j]<=angle&&angle<=c.upper[j];
    }
public:
    R5StartupTurns(Config& session,const Replies& first,const Replies& stopped)
        :savedZero_(session.zero) {
        if(!session.calibrated||!session.directionsValid)
            throw SafetyFault("R5 startup requires confirmed zero and direction; no enable");
        for(int j=0;j<16;++j) {
            const auto& a=first[j];const auto& b=stopped[j];
            const double raw=b.outputRad,sign=session.sign[j];
            if(!std::isfinite(savedZero_[j])||(sign!=1&&sign!=-1))
                throw SafetyFault(label(j,session.ids[j])+": invalid startup calibration; no enable");
            if(!std::isfinite(a.outputRad)||!std::isfinite(raw)||
               !std::isfinite(a.speedRadS)||!std::isfinite(b.speedRadS)||
               std::abs(a.speedRadS)>maxSpeed||std::abs(b.speedRadS)>maxSpeed||
               std::abs(raw-a.outputRad)>maxDrift)
                throw SafetyFault(label(j,session.ids[j])+": unstable STOP samples; no enable"
                    " (first_rad="+std::to_string(a.outputRad)+", raw_rad="+std::to_string(raw)+
                    ", first_speed="+std::to_string(a.speedRadS)+", speed="+std::to_string(b.speedRadS)+")");
            int matches=0;
            for(int offset:{-1,0,1}) {
                const double zero=savedZero_[j]+offset*turn;
                const double angle=sign*(raw-zero);
                if(!admissible(session,j,angle)||!admissible(session,j,sign*(a.outputRad-zero)))continue;
                ++matches;offsets_[j]=offset;effectiveZero_[j]=zero;startDeg_[j]=angle/deg;
            }
            if(matches!=1)
                throw SafetyFault(label(j,session.ids[j])+": no unique R5 encoder turn in startup range; no enable"
                    " (raw_rad="+std::to_string(raw)+", saved_zero_rad="+std::to_string(savedZero_[j])+
                    ", model_limit_deg="+std::to_string(envelope(j)/deg)+")");
            stoppedRaw_[j]=lastRaw_[j]=raw;
        }
        session.zero=effectiveZero_;
    }
    // Never reselect a branch in a live session, including manual release and hold.
    void observe(const Replies& feedback,const JointMask& fresh,const Config& session) {
        for(int j=0;j<16;++j)if(fresh[j]) {
            const double raw=feedback[j].outputRad;
            if(!std::isfinite(raw)||std::abs(raw-lastRaw_[j])>=im6014::pi)
                throw SafetyFault(label(j,session.ids[j])+": encoder turn jumped in active session"
                    " (previous_rad="+std::to_string(lastRaw_[j])+", raw_rad="+std::to_string(raw)+")");
            lastRaw_[j]=raw;
        }
    }
    // A second home in the same session starts from the last *target*.
    // Reject both stale/out-of-range feedback and an out-of-range interpolation origin.
    static int invalidHomeAxis(const Config& c,const Joints& actual,const Joints& target,const JointMask& fresh) {
        for(int j=0;j<16;++j)
            if(!fresh[j]||!admissible(c,j,actual[j])||!admissible(c,j,target[j]))return j;
        return -1;
    }
    std::string json(bool detail=true)const {
        std::ostringstream out;
        out<<std::setprecision(17)<<"{\"revision\":"<<revision<<",\"axis_count\":16"
           <<",\"j6_turn_offset\":"<<offsets_[j6]<<",\"j6_stop_raw_rad\":"<<stoppedRaw_[j6]
           <<",\"j6_saved_zero_rad\":"<<savedZero_[j6]<<",\"j6_effective_zero_rad\":"<<effectiveZero_[j6]
           <<",\"j6_start_model_deg\":"<<startDeg_[j6]<<",\"turn_offsets\":["<<joined(offsets_)<<']';
        if(detail)out<<",\"stop_raw_rad\":["<<joined(stoppedRaw_)<<"],\"saved_zero_rad\":["<<joined(savedZero_)
                     <<"],\"effective_zero_rad\":["<<joined(effectiveZero_)<<"],\"start_model_deg\":["<<joined(startDeg_)<<']';
        out<<'}';return out.str();
    }
};
} // namespace r4
