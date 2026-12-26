// 功能与用途：管理平滑回零与到位状态，按现有规则检查目标和反馈并控制正式运动准入。
#pragma once
#include "control.hpp"

namespace r4 {
// Home intentionally ignores operating angle bounds, as requested. The
// exception is scoped to an explicit home transaction, including a paused
// home hold. Gaits stay blocked until zero is verified; after that the shared
// joint-angle policy applies (disabled by default in revision 5).
class HomeReturnBounds {
    bool returning_=false;
    static bool homePhase(const std::string& state) {
        return state=="ENABLE"||state=="RETURN_HOME"||state=="VERIFY_HOME"||state=="CURRENT_HOLD";
    }
    static void finite(const Joints& q,const Config& c,const char* context) {
        for(int j=0;j<16;++j)if(!std::isfinite(q[j]))
            throw SafetyFault(label(j,c.ids[j])+": nonfinite "+context);
    }
    void checkPosition(const Joints& q,const Config& c,const std::string& state,const char* context)const {
        finite(q,c,context);
        if(returning_) {
            if(!homePhase(state))throw std::runtime_error("finish home before entering a gait");
        } else bounds(q,c,context);
    }
public:
    HomeReturnBounds(const Joints& initial,const Config& c,bool home):returning_(home) {
        finite(initial,c,"startup feedback");
        if(!home)bounds(initial,c,"startup feedback");
    }
    bool active()const{return returning_;}
    void begin(){returning_=true;}
    void target(const Joints& q,const Config& c,const std::string& state)const {
        checkPosition(q,c,state,"target");
    }
    void feedback(const Joints& q,const Config& c,const std::string& state)const {
        checkPosition(q,c,state,"feedback");
    }
    void faultHold(const Joints& q,const Config& c,const char* context,const JointMask* fresh=nullptr)const {
        // Preserve the home angle exception, but never bypass finite-data or
        // explicitly enabled operating bounds just because motion is frozen.
        if(!returning_){bounds(q,c,context,fresh);return;}
        for(int j=0;j<16;++j)if((!fresh||(*fresh)[j])&&!std::isfinite(q[j]))
            throw SafetyFault(label(j,c.ids[j])+": nonfinite "+context);
    }
    void complete(const Joints& q,const Config& c) {
        finite(q,c,"home feedback");
        if(maxError(q,Joints{})>c.arrival)throw std::runtime_error("home not at calibrated zero");
        bounds(q,c,"verified home feedback");
        returning_=false;
    }
};
} // namespace r4
