// 功能与用途：自动化回归：检查控制器的模拟系统调用下的调度试验和失败处理，用于板端或隔离测试环境中的功能验证。
// Fake scheduling syscalls only: this test never changes OS scheduling or ports.
#include "../scheduler_trial.hpp"
#include <iostream>
namespace {
using namespace r4;
int policy=SCHED_OTHER,priority=0,gets=0,sets=0,getError=0,setError=0;
bool mismatch=false;
void reset(){policy=SCHED_OTHER;priority=gets=sets=getError=setError=0;mismatch=false;}
int get(int& outPolicy,int& outPriority)noexcept {
    ++gets;if(getError)return getError;
    outPolicy=mismatch&&sets==1?SCHED_OTHER:policy;
    outPriority=mismatch&&sets==1?0:priority;return 0;
}
int set(int nextPolicy,int nextPriority)noexcept {
    ++sets;if(setError)return setError;policy=nextPolicy;priority=nextPriority;return 0;
}
const SchedulingApi fake{get,set};
void require(bool yes,const char* message){if(!yes)throw std::runtime_error(message);}
template<class F> void rejects(F action,const char* message) {
    bool rejected=false;try{action();}catch(const std::runtime_error&){rejected=true;}
    require(rejected,message);
}
void defaultsAndPriorityValidation() {
    reset();{MainThreadScheduler scheduler(0,fake);require(!scheduler.enabled(),"default enabled trial");}
    require(sets==0&&policy==SCHED_OTHER,"default changed policy");
    reset();getError=EPERM;
    {MainThreadScheduler scheduler(0,fake);require(scheduler.json().find("\"verified_at_start\":false")!=std::string::npos,"query failure hidden");}
    require(sets==0,"default query failure changed scheduling");
    require(schedulerTrialPriority("0")==0&&schedulerTrialPriority("10")==10&&schedulerTrialPriority("20")==20,"valid priorities rejected");
    for(const auto* value:{"","-1","21","1.5","nan","1000000000"})
        rejects([&]{schedulerTrialPriority(value);},"invalid priority accepted");
}
void explicitComparisonAndRestore() {
    reset();
    {MainThreadScheduler scheduler(10,fake);
        require(scheduler.enabled()&&policy==SCHED_RR&&priority==10,"RR not applied");
        const auto json=scheduler.json();
        require(json.find("\"policy_at_start\":\"SCHED_RR\"")!=std::string::npos,"applied policy not reported");
        require(json.find("\"priority_at_start\":10")!=std::string::npos,"priority not reported");
    }
    require(sets==2&&policy==SCHED_OTHER&&priority==0,"original policy not restored");
}
void failureDoesNotSilentlyFallBack() {
    reset();setError=EPERM;
    rejects([&]{MainThreadScheduler scheduler(10,fake);},"permission failure silently accepted");
    require(policy==SCHED_OTHER&&sets==1,"failed setter modified baseline");
    reset();getError=EPERM;
    rejects([&]{MainThreadScheduler scheduler(10,fake);},"initial query failure silently accepted");
    require(sets==0,"set attempted without known original policy");
    reset();mismatch=true;
    rejects([&]{MainThreadScheduler scheduler(10,fake);},"verification mismatch accepted");
    require(sets==2&&policy==SCHED_OTHER&&priority==0,"verification failure did not roll back");
    reset();policy=SCHED_FIFO;priority=5;
    rejects([&]{MainThreadScheduler scheduler(10,fake);},"existing custom policy overwritten");
    require(sets==0,"custom policy changed");
}
void stationaryOnlyAndLegacyCommands() {
    for(const auto* command:{"status","home","hold","stop","q"})
        require(schedulerTrialCommandAllowed(10,command),"stationary/stop command blocked");
    for(const auto* command:{"run","stage-start 4 /tmp/ref.csv","stage-next session 1 1","release 1","lock all"}) {
        require(!schedulerTrialCommandAllowed(10,command),"trial allowed gait/worker or joint action");
        require(schedulerTrialCommandAllowed(0,command),"default command behavior changed");
    }
}
}
int main() {
    try {defaultsAndPriorityValidation();explicitComparisonAndRestore();failureDoesNotSilentlyFallBack();
        stationaryOnlyAndLegacyCommands();std::cout<<"scheduler trial synthetic checks passed\n";return 0;
    } catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}
}
