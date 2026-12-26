// Offline B4 diagnostic. No device-path arguments. Inherited PTY masters
// identify the four isolated slaves. Only zero-mode requests are generated.
#include <chrono>
#include <array>
#include <cstdio>
#include <iostream>
#include <sys/ioctl.h>
#include <unistd.h>

namespace timing {
using Time = std::chrono::steady_clock::time_point;
struct Window {
    Time start{}, deadline{}, observed{};
    unsigned sent=0, received=0;
};
constexpr int cycles=3000;
static Window windows[cycles][4];
static int cycle=0;
static long long us(Time t) {
    return std::chrono::duration_cast<std::chrono::microseconds>(t.time_since_epoch()).count();
}
#ifdef PTY_QUEUE_SAMPLE
static std::array<int,4> masters{};
static int schedFd=-1;
static long long waitBefore=-1;
static long long waitNs() {
    char s[128]{};
    if(schedFd<0 || ::pread(schedFd,s,sizeof(s)-1,0)<=0) return -1;
    long long runtime=0,wait=0;
    return std::sscanf(s,"%lld %lld",&runtime,&wait)==2 ? wait : -1;
}
// Only after the existing receive deadline has been evaluated. FIONREAD
// does not consume bytes. The emulator can race with this observation.
static void snapshot(int slot) {
    const auto begin=us(std::chrono::steady_clock::now());
    std::array<int,4> queued{};
    for(int i=0;i<4;++i)
        if(::ioctl(masters[i],FIONREAD,&queued[i])!=0) queued[i]=-1;
    const auto end=us(std::chrono::steady_clock::now());
    std::cerr<<"QUEUE "<<cycle<<" "<<slot<<" "<<begin<<" "<<end;
    for(int n:queued) std::cerr<<" "<<n;
    std::cerr<<" "<<waitBefore<<" "<<waitNs()<<"\n";
}
#endif
}

// The launcher creates this header in the timing directory. It adds
// timestamp capture at the end of each slot of the original exchange.
#include "timed_transport.hpp"

int main(int argc,char** argv) try {
    using namespace timing;
#ifdef PTY_QUEUE_SAMPLE
    if(argc!=6) throw std::runtime_error("need four PTY masters and a scheduling counter");
    schedFd=std::stoi(argv[5]);
#else
    if(argc!=5) throw std::runtime_error("need four inherited PTY masters");
#endif
    r4::Ports ports;
    for(int ch=0;ch<4;++ch) {
        unsigned n=0;
        if(::ioctl(std::stoi(argv[ch+1]),TIOCGPTN,&n)!=0)
            throw std::runtime_error("refusing non-PTY descriptor");
#ifdef PTY_QUEUE_SAMPLE
        masters[ch]=std::stoi(argv[ch+1]);
#endif
        ports[ch]="/dev/pts/"+std::to_string(n);
    }
    r4::Buses bus(ports,r4::defaultIds);
    const auto frames=bus.stopped();
    r4::Replies previous{};
    bool failed=false;
    // Touch the sample buffer before the first measured transaction.
    for(auto& row:windows) for(auto& w:row) w.start=r4::Clock::now();
    for(cycle=0;cycle<cycles;++cycle) {
#ifdef PTY_QUEUE_SAMPLE
        waitBefore=waitNs();
#endif
        const auto start=r4::Clock::now();
        const auto result=bus.exchangeLive(frames,previous);
        for(int ch=0;ch<4;++ch) if(!result.fresh[ch]) {
            std::cerr<<"MISS "<<cycle<<" ch="<<ch<<" "<<result.errors[ch]<<"\n";
            failed=true;
        }
        if(result.schedulerGap) std::cerr<<"SCHEDULER_GAP "<<cycle<<"\n";
        if(result.schedulerGap || failed) {
            failed=true;
            break;
        }
        previous=result.feedback;
        for(const auto& reply:previous)
            if(reply.mode!=0) throw std::runtime_error("unexpected feedback mode");
        std::this_thread::sleep_until(start+std::chrono::milliseconds(10));
    }
    // Close the PTYs before printing. No further commands, retries or
    // recovery after a missed exchange. The launcher retains the anchors.
    bus.close();
    for(int i=0;i<cycles && i<=cycle;++i)
        for(int slot=0;slot<4;++slot) {
            const auto& w=windows[i][slot];
            if(!w.sent) continue;
            std::cout<<i<<" "<<slot<<" "<<us(w.start)<<" "<<us(w.deadline)<<" "
                     <<us(w.observed)<<" "<<w.sent<<" "<<w.received<<"\n";
        }
    return failed?3:0;
} catch(const std::exception& e) {
    std::cerr<<"TIMING_ERROR "<<e.what()<<"\n";
    return 1;
}
