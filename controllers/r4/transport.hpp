// 功能与用途：管理四路电机串口与逐周期收发，校验反馈并隔离不可用通道。
#pragma once
#include "im6014.hpp"
#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <iostream>
#include <limits>
#include <poll.h>
#include <set>
#include <string>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace r4 {
using Clock=std::chrono::steady_clock;
using Frames=std::array<im6014::Command,16>;
using Ports=std::array<std::string,4>;
using Ids=std::array<int,16>;
using ChannelMask=std::array<bool,4>;
// Explicit motor/encoding safety failures retain the original global STOP.
// Other runtime exceptions are handled by the resident fault-hold policy.
class SafetyFault:public std::runtime_error {
public:using std::runtime_error::runtime_error;
};
inline constexpr std::array<const char*,4> legs{{"front_left","front_right","rear_left","rear_right"}};
// User-confirmed assembly: both front legs ID1..4, both rear legs ID5..8.
// Model/software order remains FL4, FR4, RL4, RR4; channels are unchanged.
inline constexpr Ids defaultIds{{1,2,3,4,1,2,3,4,5,6,7,8,5,6,7,8}};
inline constexpr double deg=im6014::pi/180.;
inline std::string label(int j,int id) {
    return "J"+std::to_string(j+1)+"/"+legs[j/4]+"_j"+std::to_string(j%4+1)+
           "/CH"+std::to_string(j/4+1)+"/ID"+std::to_string(id);
}
inline im6014::Command command(int id,double q,double dq,double kp,double kd,double tau) {
    auto out=im6014::position(id,q,kp,kd);
    auto encode=[](double x) {
        const double n=std::round(x);
        if(!std::isfinite(n)||n<-32768||n>32767)throw std::runtime_error("IM6014 speed/torque cannot be encoded");
        return static_cast<uint16_t>(static_cast<int16_t>(n));
    };
    im6014::put16(out.data()+4,encode(tau/im6014::ratio*2560));
    im6014::put16(out.data()+6,encode(dq*im6014::ratio*64/(2*im6014::pi)));
    im6014::put32(out.data()+16,im6014::crc(out.data(),4));return out;
}
struct Feedback:im6014::Reply {int driverC=0,windingC=0;};
using Replies=std::array<Feedback,16>;
struct Termios2 {tcflag_t in,out,control,local;cc_t line,chars[19];speed_t input,output;};
inline int openPort(const std::string& path,bool latency) {
    if(latency) {
        char resolved[4096]{};
        const std::string actual=::realpath(path.c_str(),resolved)?resolved:path;
        const auto device=actual.substr(actual.find_last_of('/')+1);
        std::ifstream input("/sys/bus/usb-serial/devices/"+device+"/latency_timer");
        unsigned value=0;
        if(input>>value)if(value!=1)throw std::runtime_error(path+": set latency_timer to 1ms first (hw latency)");
    }
    const int fd=::open(path.c_str(),O_RDWR|O_NOCTTY|O_NONBLOCK|O_CLOEXEC);
    if(fd<0)throw std::runtime_error(path+": "+std::strerror(errno));
    try {
        if(::flock(fd,LOCK_EX|LOCK_NB)!=0)throw std::runtime_error(path+": serial already owned by another controller");
        Termios2 t{};
        if(::ioctl(fd,_IOR('T',0x2a,Termios2),&t)!=0)throw std::runtime_error("TCGETS2 failed");
        t.in=t.out=t.local=0;t.control&=~(PARENB|CSTOPB|CSIZE|CRTSCTS|0010017U);
        t.control|=CS8|CREAD|CLOCAL|0010000U;t.input=t.output=4000000;
        t.chars[VMIN]=t.chars[VTIME]=0;
        if(::ioctl(fd,_IOW('T',0x2b,Termios2),&t)!=0||
           ::ioctl(fd,_IOR('T',0x2a,Termios2),&t)!=0||t.input!=4000000||t.output!=4000000)
            throw std::runtime_error("adapter did not accept 4Mbps");
        if(::tcflush(fd,TCIOFLUSH)!=0)throw std::runtime_error("serial flush failed");
    } catch(...) {::close(fd);throw;}
    return fd;
}
inline void writeFrame(int fd,const im6014::Command& frame,Clock::time_point deadline) {
    std::size_t at=0;
    while(at<frame.size()) {
        const auto n=::write(fd,frame.data()+at,frame.size()-at);
        if(n>0){at+=static_cast<std::size_t>(n);continue;}
        if(n<0&&errno==EINTR)continue;
        if(n<0&&(errno==EAGAIN||errno==EWOULDBLOCK)&&Clock::now()<deadline) {
            pollfd p{fd,POLLOUT,0};::poll(&p,1,1);continue;
        }
        throw std::runtime_error("serial write failed or timed out");
    }
}
// Exactly one reply per channel and slot. Keep only the unfinished suffix
// between reads. Never carry bytes across IDs, slots or control cycles.
class LiveReplyBuffer {
    static constexpr std::size_t frameSize=im6014::RawReply{}.size();
    std::array<uint8_t,256+frameSize-1> data_;
    std::size_t used_=0,total_=0,badCrc_=0;
public:
    bool accept(const uint8_t* bytes,std::size_t n,im6014::RawReply& raw) {
        if(n>256 || used_>=frameSize)throw std::runtime_error("invalid serial read length");
        std::copy_n(bytes,n,data_.data()+used_);
        used_+=n;total_+=n;
        std::size_t i=0;
        for(;i+frameSize<=used_;++i) {
            const auto* p=data_.data()+i;
            if(p[0]!=0xfc||p[1]!=0xee)continue;
            if(im6014::crc(p+2,5)!=im6014::u32(p+22)){++badCrc_;continue;}
            std::copy_n(p,frameSize,raw.begin());
            used_=0;
            return true;
        }
        used_-=i;
        if(i&&used_)std::memmove(data_.data(),data_.data()+i,used_);
        return false;
    }
    std::size_t bytesRead()const noexcept{return total_;}
    std::size_t crcErrors()const noexcept{return badCrc_;}
};
// One outstanding ID per physical channel. All four requests are sent before
// polling all four replies against the same deadline; no per-port threads.
class Buses {
    std::array<int,4> fd_{{-1,-1,-1,-1}};
    Ids ids_;
    ChannelMask quarantined_{};
    std::array<std::string,4> channelErrors_{};
    bool stopOnDestroy_=true;
public:
    struct LiveReplies {
        Replies feedback;
        ChannelMask fresh{};
        std::array<std::string,4> errors;
        bool schedulerGap=false;
        std::array<bool,16> freshAxes{};
    };
    Buses(const Ports& ports,const Ids& ids,bool partial=false):ids_(ids) {
        try {
            std::set<dev_t> devices;
            std::string failures;
            for(int c=0;c<4;++c) {
                try {
                    struct stat s{};
                    if(::stat(ports[c].c_str(),&s)!=0||!S_ISCHR(s.st_mode))
                        throw std::runtime_error("not a serial character device: "+ports[c]);
                    if(!devices.insert(s.st_rdev).second)throw std::runtime_error("duplicate physical serial channel");
                    fd_[c]=openPort(ports[c],!partial);
                } catch(const std::exception& e) {
                    const auto error="CH"+std::to_string(c+1)+": "+e.what();
                    if(!partial)failures+=error+"; ";
                    else std::cerr<<error<<'\n';
                }
            }
            if(!failures.empty())throw std::runtime_error(failures);
        } catch(...) {stop();close();throw;}
    }
    Buses(const Buses&)=delete;
    Buses& operator=(const Buses&)=delete;
    ~Buses(){if(stopOnDestroy_)stop();close();}
    // Once armed, unexpected stack unwinding must not secretly STOP healthy
    // channels. Explicit shutdown and SafetyFault paths still call stop().
    void preserveOnUnexpectedExit()noexcept{stopOnDestroy_=false;}
    ChannelMask available()const {
        ChannelMask out{};for(int c=0;c<4;++c)out[c]=fd_[c]>=0&&!quarantined_[c];return out;
    }
    void close()noexcept {for(int& fd:fd_)if(fd>=0){::close(fd);fd=-1;}}
    void stop()noexcept {
        // Independent of feedback, calibration, gains, trajectory and failed
        // channels. A missing first channel cannot suppress STOP on the rest.
        for(int attempt=0;attempt<3;++attempt)for(int id=0;id<=14;++id) {
            for(int c=0;c<4;++c)if(fd_[c]>=0)try {
                writeFrame(fd_[c],im6014::stop(id),Clock::now()+std::chrono::milliseconds(3));
            } catch(...) {}
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    bool confirmStopped()noexcept {
        bool all=true;
        for(int c=0;c<4;++c) {
            if(fd_[c]<0){all=false;continue;}
            for(int slot=0;slot<4;++slot) {
                bool confirmed=false;
                for(int attempt=0;attempt<3&&!confirmed;++attempt)try {
                    ::tcflush(fd_[c],TCIFLUSH);
                    const auto deadline=Clock::now()+std::chrono::milliseconds(8);
                    writeFrame(fd_[c],im6014::stop(ids_[4*c+slot]),deadline);
                    std::vector<uint8_t> bytes;
                    while(Clock::now()<deadline&&!confirmed) {
                        pollfd p{fd_[c],POLLIN,0};if(::poll(&p,1,1)<=0)continue;
                        uint8_t b[128];const auto n=::read(fd_[c],b,sizeof(b));
                        if(n<=0)continue;
                        bytes.insert(bytes.end(),b,b+n);
                        while(bytes.size()>=26) {
                            im6014::RawReply raw{};std::copy_n(bytes.begin(),26,raw.begin());
                            if(raw[0]==0xfc&&raw[1]==0xee&&im6014::crc(raw.data()+2,5)==im6014::u32(raw.data()+22)) {
                                const auto reply=im6014::decode(raw);
                                if(reply.id==ids_[4*c+slot]&&reply.mode==0)confirmed=true;
                                bytes.erase(bytes.begin(),bytes.begin()+26);
                            } else bytes.erase(bytes.begin());
                        }
                    }
                } catch(...) {}
                if(!confirmed){all=false;std::cerr<<label(4*c+slot,ids_[4*c+slot])<<": STOP not confirmed\n";}
            }
        }
        return all;
    }
    Replies exchange(const Frames& frames) {
        Replies result{};
        for(int c=0;c<4;++c) {
            if(fd_[c]<0)throw std::runtime_error("CH"+std::to_string(c+1)+" unavailable");
            if(::tcflush(fd_[c],TCIFLUSH)!=0)throw std::runtime_error("serial flush failed");
        }
        for(int slot=0;slot<4;++slot) {
            const auto deadline=Clock::now()+std::chrono::milliseconds(6);
            for(int c=0;c<4;++c)writeFrame(fd_[c],frames[4*c+slot],deadline);
            std::array<bool,4> received{};
            std::array<std::vector<uint8_t>,4> buffers;
            int pending=4;
            while(pending&&Clock::now()<deadline) {
                std::array<pollfd,4> descriptors{};
                for(int c=0;c<4;++c)descriptors[c]={received[c]?-1:fd_[c],POLLIN,0};
                const int ms=std::max(1,static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(deadline-Clock::now()).count()));
                const int ready=::poll(descriptors.data(),4,ms);
                if(ready<0&&errno==EINTR)continue;
                if(ready<0)throw std::runtime_error("four-channel poll failed");
                for(int c=0;c<4;++c) {
                    const auto events=descriptors[c].revents;
                    if(events&(POLLERR|POLLHUP|POLLNVAL))throw std::runtime_error("CH"+std::to_string(c+1)+" disconnected");
                    if(!(events&POLLIN))continue;
                    uint8_t data[256];const auto n=::read(fd_[c],data,sizeof(data));
                    if(n<0&&(errno==EINTR||errno==EAGAIN))continue;
                    if(n<=0)throw std::runtime_error("serial read failed");
                    auto& b=buffers[c];b.insert(b.end(),data,data+n);
                    if(b.size()>4096)throw std::runtime_error("excess serial noise");
                    while(b.size()>=26) {
                        im6014::RawReply raw{};std::copy_n(b.begin(),26,raw.begin());
                        if(raw[0]!=0xfc||raw[1]!=0xee||im6014::crc(raw.data()+2,5)!=im6014::u32(raw.data()+22)) {
                            b.erase(b.begin());continue;
                        }
                        auto& r=result[4*c+slot];
                        static_cast<im6014::Reply&>(r)=im6014::decode(raw);
                        if(r.id!=ids_[4*c+slot])throw std::runtime_error(label(4*c+slot,ids_[4*c+slot])+": feedback ID mismatch");
                        r.driverC=static_cast<int8_t>(raw[3]);r.windingC=raw[4];
                        received[c]=true;--pending;break;
                    }
                }
            }
            for(int c=0;c<4;++c)if(!received[c])throw std::runtime_error(label(4*c+slot,ids_[4*c+slot])+": feedback timeout/CRC failure");
        }
        return result;
    }
    LiveReplies exchangeLive(const Frames& frames,const Replies& previous) {
        LiveReplies result{previous,{},channelErrors_};
        auto failed=[&](int c,const std::string& reason) {
            quarantined_[c]=true;
            channelErrors_[c]="CH"+std::to_string(c+1)+": "+reason;
            result.errors[c]=channelErrors_[c];result.fresh[c]=false;
        };
        for(int c=0;c<4;++c) {
            if(quarantined_[c])continue;
            if(fd_[c]<0){failed(c,"serial descriptor unavailable");continue;}
            if(::tcflush(fd_[c],TCIFLUSH)!=0)failed(c,"serial flush failed errno="+std::to_string(errno)+" "+std::strerror(errno));
        }
        for(int slot=0;slot<4;++slot) {
            std::array<bool,4> sent{},received{};
            std::array<LiveReplyBuffer,4> buffers;
            int pending=0;
            const auto writeDeadline=Clock::now()+std::chrono::milliseconds(3);
            for(int c=0;c<4;++c)if(!quarantined_[c]) {
                try {writeFrame(fd_[c],frames[4*c+slot],writeDeadline);sent[c]=true;++pending;}
                catch(const std::exception& e){failed(c,e.what());}
            }
            // Give the other ports their receive window even if one failed
            // write consumed its deadline; a single bad port must not turn
            // the remaining ports into artificial response timeouts.
            const auto deadline=Clock::now()+std::chrono::milliseconds(6);
            while(pending&&Clock::now()<deadline) {
                std::array<pollfd,4> descriptors{};
                for(int c=0;c<4;++c)descriptors[c]={sent[c]&&!received[c]&&!quarantined_[c]?fd_[c]:-1,POLLIN,0};
                const int ms=std::max(1,static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(deadline-Clock::now()).count()));
                const int ready=::poll(descriptors.data(),4,ms);
                if(Clock::now()>deadline+std::chrono::milliseconds(30)) {
                    result.fresh={};result.schedulerGap=true;return result;
                }
                if(ready<0&&errno==EINTR)continue;
                if(ready<0) {
                    const auto reason="four-channel poll failed errno="+std::to_string(errno);
                    for(int c=0;c<4;++c)if(sent[c]&&!received[c]&&!quarantined_[c])failed(c,reason);
                    pending=0;break;
                }
                for(int c=0;c<4;++c) {
                    const auto events=descriptors[c].revents;
                    if(!sent[c]||received[c]||quarantined_[c])continue;
                    if(events&(POLLERR|POLLHUP|POLLNVAL)) {
                        failed(c,"serial poll revents="+std::to_string(events)+" (ERR="+std::to_string(bool(events&POLLERR))+",HUP="+std::to_string(bool(events&POLLHUP))+",NVAL="+std::to_string(bool(events&POLLNVAL))+")");
                        --pending;continue;
                    }
                    if(!(events&POLLIN))continue;
                    uint8_t bytes[256];const auto n=::read(fd_[c],bytes,sizeof(bytes));
                    if(n<0&&(errno==EINTR||errno==EAGAIN))continue;
                    if(n<=0){failed(c,"serial read failed errno="+std::to_string(errno));--pending;continue;}
                    if(buffers[c].bytesRead()+static_cast<std::size_t>(n)>4096){
                        failed(c,"excess serial noise");--pending;continue;
                    }
                    im6014::RawReply raw{};
                    if(buffers[c].accept(bytes,static_cast<std::size_t>(n),raw)) {
                        Feedback reply;static_cast<im6014::Reply&>(reply)=im6014::decode(raw);
                        if(reply.id!=ids_[4*c+slot])throw SafetyFault(label(4*c+slot,ids_[4*c+slot])+": feedback ID mismatch");
                        reply.driverC=static_cast<int8_t>(raw[3]);reply.windingC=raw[4];
                        result.feedback[4*c+slot]=reply;result.freshAxes[4*c+slot]=true;received[c]=true;--pending;
                    }
                }
            }
            if(pending) {
                const auto end=Clock::now();
                if(end>deadline+std::chrono::milliseconds(30)) {
                    result.fresh={};result.schedulerGap=true;return result;
                }
                // Same observation instant for every missing channel in this slot.
                const auto late=std::chrono::duration_cast<std::chrono::microseconds>(end-deadline).count();
                for(int c=0;c<4;++c)if(sent[c]&&!received[c]&&!quarantined_[c])
                    failed(c,label(4*c+slot,ids_[4*c+slot])+": feedback timeout/CRC failure rx_bytes="+
                        std::to_string(buffers[c].bytesRead())+" crc_bad="+std::to_string(buffers[c].crcErrors())+
                        " pending="+std::to_string(pending)+" late_us="+std::to_string(late));
            }
        }
        for(int c=0;c<4;++c) {
            result.fresh[c]=!quarantined_[c];
            // Keep individual valid replies even if a later axis on this
            // channel failed. Their driver safety flags must still be checked.
        }
        return result;
    }
    Frames stopped()const {Frames f{};for(int j=0;j<16;++j)f[j]=im6014::stop(ids_[j]);return f;}
};
} // namespace r4
