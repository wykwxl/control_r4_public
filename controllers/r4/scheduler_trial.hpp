// 功能与用途：封装显式调度试验与调度状态核对，并为日志线程提供普通调度设置。
#pragma once
#include <cerrno>
#include <cstring>
#include <pthread.h>
#include <sched.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/syscall.h>
#include <unistd.h>

namespace r4 {
inline int schedulerTrialPriority(const std::string& text) {
    if(text.empty()||text.size()>2||text.find_first_not_of("0123456789")!=std::string::npos)
        throw std::runtime_error("scheduler trial priority must be an integer in 0..20");
    int value=0;for(char ch:text)value=value*10+ch-'0';
    if(value>20)throw std::runtime_error("scheduler trial priority must be an integer in 0..20");
    return value;
}
inline bool schedulerTrialCommandAllowed(int priority,const std::string& text)noexcept {
    return priority==0||text=="status"||text=="hold"||text=="home"||text=="stop"||text=="q";
}
inline int currentThreadScheduling(int& policy,int& priority)noexcept {
    sched_param parameter{};
    const int error=::pthread_getschedparam(::pthread_self(),&policy,&parameter);
    if(!error)priority=parameter.sched_priority;
    return error;
}
inline int setCurrentThreadScheduling(int policy,int priority)noexcept {
    sched_param parameter{};parameter.sched_priority=priority;
    return ::pthread_setschedparam(::pthread_self(),policy,&parameter);
}
struct SchedulingApi {
    int(*get)(int&,int&)noexcept=currentThreadScheduling;
    int(*set)(int,int)noexcept=setCurrentThreadScheduling;
};
// Constructed on the main thread before any Buses object. Only an explicitly
// requested stationary experiment changes scheduling. No process-wide policy,
// CPU affinity, limits, or kernel settings are changed.
class MainThreadScheduler {
public:
    static constexpr unsigned revision=1;
    explicit MainThreadScheduler(int requested=0,SchedulingApi api={})
        :api_(api),requested_(requested),tid_(::syscall(SYS_gettid)) {
        if(requested<0||requested>20)throw std::runtime_error("scheduler trial priority outside 0..20");
        queryError_=api_.get(originalPolicy_,originalPriority_);
        policy_=originalPolicy_;priority_=originalPriority_;
        if(queryError_) {
            if(requested_)fail("cannot query main thread scheduling",queryError_);
            return; // A read-only query failure must not change legacy startup.
        }
        verified_=true;
        if(!requested_)return;
        if(originalPolicy_!=SCHED_OTHER||originalPriority_!=0)
            throw std::runtime_error("scheduler trial requires a SCHED_OTHER/0 baseline; no serial opened");
        const int low=::sched_get_priority_min(SCHED_RR),high=::sched_get_priority_max(SCHED_RR);
        if(low<0||high<0||requested_<low||requested_>high)
            throw std::runtime_error("requested SCHED_RR priority unavailable; no serial opened");
        const int error=api_.set(SCHED_RR,requested_);
        if(error)fail("cannot set main thread SCHED_RR",error);
        applied_=true;
        const int verification=api_.get(policy_,priority_);
        if(verification||policy_!=SCHED_RR||priority_!=requested_) {
            const int rollback=api_.set(originalPolicy_,originalPriority_);applied_=false;
            throw std::runtime_error("scheduler trial verification failed; rollback_error="+
                                     std::to_string(rollback)+"; no serial opened");
        }
    }
    ~MainThreadScheduler()noexcept {
        if(applied_&&::syscall(SYS_gettid)==tid_)api_.set(originalPolicy_,originalPriority_);
    }
    MainThreadScheduler(const MainThreadScheduler&)=delete;
    MainThreadScheduler& operator=(const MainThreadScheduler&)=delete;
    bool enabled()const noexcept{return requested_>0;}
    int requested()const noexcept{return requested_;}
    std::string json()const {
        std::ostringstream out;
        out<<"{\"revision\":"<<revision<<",\"requested_priority\":"<<requested_
            <<",\"enabled\":"<<(enabled()?"true":"false")
            <<",\"stationary_only\":"<<(enabled()?"true":"false")
            <<",\"applied\":"<<(applied_?"true":"false")
            <<",\"verified_at_start\":"<<(verified_?"true":"false")
            <<",\"main_tid\":"<<tid_<<",\"policy_at_start\":\""<<policyName(policy_)<<'"'
            <<",\"policy_at_start_code\":"<<policy_<<",\"priority_at_start\":"<<priority_
            <<",\"original_policy\":\""<<policyName(originalPolicy_)<<'"'
            <<",\"original_priority\":"<<originalPriority_<<",\"query_error\":"<<queryError_<<'}';
        return out.str();
    }
private:
    SchedulingApi api_;
    int requested_=0,originalPolicy_=-1,originalPriority_=0,policy_=-1,priority_=0,queryError_=0;
    long tid_=0;
    bool verified_=false,applied_=false;
    [[noreturn]] static void fail(const char* message,int error) {
        throw std::runtime_error(std::string(message)+": "+std::strerror(error)+"; no serial opened");
    }
    static const char* policyName(int policy)noexcept {
        switch(policy){case SCHED_OTHER:return "SCHED_OTHER";case SCHED_RR:return "SCHED_RR";
            case SCHED_FIFO:return "SCHED_FIFO";default:return "UNKNOWN";}
    }
};
} // namespace r4
