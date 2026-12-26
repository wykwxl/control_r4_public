// 功能与用途：记录运行故障并冻结动作目标，保留可通信通道的控制及故障追踪信息。
#pragma once
#include "control.hpp"

namespace r4 {
// Latch a stopped *motion*, never an all-axis STOP. No automatic resumption,
// reconnection, FOC re-enabling or clearing of the user's release mask.
struct RuntimeFaultHold {
    bool active=false;
    unsigned long long count=0;
    double since=0;
    std::string firstReason,lastReason;
    Reference frozen;
    bool note(const std::string& reason,double now,const Reference& lastValidated,const Loads& gains) {
        const bool changed=!active||reason!=lastReason;
        if(!active) {
            active=true;since=now;firstReason=reason;frozen=lastValidated;
            frozen.dq={};frozen.tau={};frozen.load=gains;frozen.phase="FAULT_HOLD";
        }
        lastReason=reason;++count;return changed;
    }
};
} // namespace r4
