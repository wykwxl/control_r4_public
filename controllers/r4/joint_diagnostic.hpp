// 功能与用途：实现指定关节手动释放与按当前角度平滑锁回，其他关节继续保持；不生成角度动作。
#pragma once
#include "control.hpp"

namespace r4 {
// Manual diagnostic only: never generates an angle trajectory. The resident
// motor thread changes the release mask atomically and keeps other targets.
class JointRelease {
public:
    JointMask released{},relocking{};
    Joints origin{},lockStarted{};
    bool active=false,homeRequired=false;
    static constexpr double lockSeconds=1.;
    bool anyReleased()const {
        return std::any_of(released.begin(),released.end(),[](bool x){return x;});
    }
    bool anyRelocking()const {
        return std::any_of(relocking.begin(),relocking.end(),[](bool x){return x;});
    }
    void release(const JointMask& selected,const Joints& actual,Reference& held) {
        for(int j=0;j<16;++j)if(selected[j]) {
            if(!released[j])origin[j]=actual[j];
            released[j]=true;relocking[j]=false;held.q[j]=actual[j];
        }
        active=homeRequired=true;
    }
    JointMask lock(const JointMask& selected,const Joints& actual,double now,Reference& held) {
        JointMask changed{};
        for(int j=0;j<16;++j)if(selected[j]&&released[j]) {
            released[j]=false;relocking[j]=true;lockStarted[j]=now;
            held.q[j]=actual[j];changed[j]=true;
        }
        return changed;
    }
    Joints update(const Joints& actual,double now,Reference& held) {
        auto rigidity=fullRigidity();
        for(int j=0;j<16;++j) {
            if(released[j]){held.q[j]=actual[j];rigidity[j]=0;}
            else if(relocking[j]) {
                rigidity[j]=smooth((now-lockStarted[j])/lockSeconds);
                if(now-lockStarted[j]>=lockSeconds)relocking[j]=false;
            }
        }
        return rigidity;
    }
    const char* state()const {
        return anyReleased()?"MANUAL_RELEASE":anyRelocking()?"MANUAL_LOCKING":"MANUAL_HOLD";
    }
    void homeComplete(){active=homeRequired=false;}
};
} // namespace r4
