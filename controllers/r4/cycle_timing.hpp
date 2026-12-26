// 功能与用途：记录控制周期各阶段耗时和异常周期快照，用于定位30ms间隔超时。
#pragma once
#include <algorithm>
#include <array>
#include <cstddef>
#include <iomanip>
#include <sstream>
#include <string>

namespace r4 {
// Observation only: fixed storage, no clock reads, allocation or I/O while
// sampling. JSON is produced only for an existing status/summary request.
class CycleTimingProbe {
public:
    enum Cut : unsigned { Start, RequestsEnd, ControlEnd, ExchangeEnd,
        FeedbackEnd, CsvBegin, CsvEnd, ConsoleBegin, End, CutCount };
    struct Sample {
        bool valid=false,complete=false,anchorReset=false,waited=false,previousAnchorReset=false;
        unsigned long long cycle=0;
        unsigned marks=0;
        double time=0,rawDtMs=0,controlDtMs=0,plannedSleepMs=0,sleepMs=0,
            entryLateMs=0,wakeLateMs=0,wakeExtraMs=0,beforeSleepMs=0;
        std::array<double,CutCount> at{};
        bool measured(Cut a,Cut b)const noexcept {
            return (marks&(1u<<a))&&(marks&(1u<<b));
        }
        double duration(Cut a,Cut b)const noexcept {
            return std::max(0.,(at[b]-at[a])*1000.);
        }
    };
    template<std::size_t N> struct Text {
        std::array<char,N> bytes{};
        std::size_t size=0;
        bool truncated=false;
        void assign(const std::string& source)noexcept {
            size=std::min(N,source.size());
            // Do not cut a UTF-8 character between its leading/continuation bytes.
            while(size<source.size()&&size>0&&
                  (static_cast<unsigned char>(source[size])&0xc0)==0x80)--size;
            std::copy_n(source.data(),size,bytes.data());truncated=size<source.size();
        }
    };
    struct Event {
        unsigned long long ordinal=0,cycle=0,run=0,gate=0;
        std::size_t index=0;
        double time=0;
        Text<160> reason;
        Text<32> state,phase;
        Sample previous,current;
    };
    static constexpr unsigned revision=1;
    static constexpr std::size_t capacity=4;

    void prepareWait(double entry,double deadline,bool first)noexcept {
        current_=Sample{};current_.cycle=++cycles_;
        waitEntry_=entry;deadline_=deadline;first_=first;
    }
    void begin(double now,double elapsed,double rawDt)noexcept {
        current_.valid=true;current_.time=elapsed;current_.rawDtMs=rawDt*1000.;
        current_.controlDtMs=rawDt>.030?10.:rawDt*1000.;
        current_.waited=!first_;current_.previousAnchorReset=last_.anchorReset;
        if(!first_) {
            current_.plannedSleepMs=std::max(0.,(deadline_-waitEntry_)*1000.);
            current_.sleepMs=std::max(0.,(now-waitEntry_)*1000.);
            current_.entryLateMs=std::max(0.,(waitEntry_-deadline_)*1000.);
            current_.wakeLateMs=std::max(0.,(now-deadline_)*1000.);
            current_.wakeExtraMs=std::max(0.,(now-std::max(waitEntry_,deadline_))*1000.);
            if(last_.valid&&(last_.marks&(1u<<End)))
                current_.beforeSleepMs=std::max(0.,(waitEntry_-last_.at[End])*1000.);
            if(rawDt>.030)++gaps_;
        }
        mark(Start,now);
    }
    void mark(Cut cut,double now)noexcept {
        if(current_.valid){current_.at[cut]=now;current_.marks|=1u<<cut;}
    }
    void finish(double now,bool normal=true)noexcept {
        if(!current_.valid)return;
        mark(End,now);
        current_.complete=normal&&current_.marks==((1u<<CutCount)-1);
        current_.anchorReset=!normal;
        if(current_.complete) {
            ++complete_;
            peakInterval_=std::max(peakInterval_,current_.rawDtMs);
            peakWake_=std::max(peakWake_,current_.wakeExtraMs);
            peakWork_=std::max(peakWork_,current_.duration(Start,End));
            peakSerial_=std::max(peakSerial_,current_.duration(ControlEnd,ExchangeEnd));
            peakRequests_=std::max(peakRequests_,current_.duration(Start,RequestsEnd));
            peakConsole_=std::max(peakConsole_,current_.duration(ConsoleBegin,End));
            if(current_.duration(Start,End)>10.)++overBudget_;
        }
        for(std::size_t i=0;i<stored_;++i)
            if(events_[i].cycle==current_.cycle)events_[i].current=current_;
        last_=current_;
    }
    void note(const std::string& reason,double elapsed,const std::string& state,
              const std::string& phase,std::size_t index,unsigned long long run,
              unsigned long long gate)noexcept {
        ++seen_;
        if(stored_==capacity)return;
        auto& event=events_[stored_++];event.ordinal=seen_;event.cycle=current_.cycle;
        event.time=elapsed;event.index=index;event.run=run;event.gate=gate;
        event.reason.assign(reason);event.state.assign(state);event.phase.assign(phase);
        event.previous=last_;event.current=current_;
    }
    const Sample& last()const noexcept{return last_;}
    const Event& event(std::size_t i)const noexcept{return events_[i];}
    unsigned long long seen()const noexcept{return seen_;}
    unsigned long long gaps()const noexcept{return gaps_;}
    std::size_t stored()const noexcept{return stored_;}
    std::string totalsJson()const {
        std::ostringstream out;
        out<<std::setprecision(8)<<"{\"complete\":"<<complete_<<",\"work_over_10ms\":"<<overBudget_
           <<",\"peak_interval_ms\":"<<peakInterval_<<",\"peak_wake_extra_ms\":"<<peakWake_
           <<",\"peak_work_ms\":"<<peakWork_<<",\"peak_serial_ms\":"<<peakSerial_
           <<",\"peak_requests_ms\":"<<peakRequests_<<",\"peak_console_ms\":"<<peakConsole_<<'}';
        return out.str();
    }
    std::string json()const {
        std::ostringstream out;out<<std::setprecision(12)
            <<"{\"revision\":"<<revision<<",\"capacity\":"<<capacity<<",\"events_seen\":"<<seen_
            <<",\"events_stored\":"<<stored_<<",\"events_not_stored\":"<<(seen_-stored_)
            <<",\"deadline_gap_count\":"<<gaps_<<",\"last_cycle\":";
        sampleJson(out,last_);out<<",\"events\":[";
        for(std::size_t i=0;i<stored_;++i) {
            if(i)out<<',';
            const auto& event=events_[i];
            out<<"{\"ordinal\":"<<event.ordinal<<",\"t_s\":"<<event.time
                <<",\"cycle\":"<<event.cycle<<",\"source_index\":"<<event.index
                <<",\"stage_run\":"<<event.run<<",\"stage_gate\":"<<event.gate<<",\"reason\":";
            textJson(out,event.reason);out<<",\"state_before_fault\":";textJson(out,event.state);
            out<<",\"phase_before_fault\":";textJson(out,event.phase);
            out<<",\"text_truncated\":"<<((event.reason.truncated||event.state.truncated||event.phase.truncated)?"true":"false")
                <<",\"previous_cycle\":";sampleJson(out,event.previous);
            out<<",\"fault_cycle\":";
            // A mid-cycle summary can include marks observed since note().
            sampleJson(out,current_.valid&&event.cycle==current_.cycle?current_:event.current);
            out<<'}';
        }
        out<<"]}";return out.str();
    }
private:
    unsigned long long complete_=0,overBudget_=0;
    double peakInterval_=0,peakWake_=0,peakWork_=0,peakSerial_=0,peakRequests_=0,peakConsole_=0;
    Sample current_,last_;
    std::array<Event,capacity> events_{};
    std::size_t stored_=0;
    unsigned long long cycles_=0,seen_=0,gaps_=0;
    double waitEntry_=0,deadline_=0;
    bool first_=true;
    template<std::size_t N> static void textJson(std::ostream& out,const Text<N>& text) {
        static constexpr char hex[]="0123456789abcdef";
        out<<'"';
        for(std::size_t i=0;i<text.size;++i) {
            const auto ch=static_cast<unsigned char>(text.bytes[i]);
            if(ch=='"'||ch=='\\')out<<'\\'<<static_cast<char>(ch);
            else if(ch<0x20)out<<"\\u00"<<hex[ch>>4]<<hex[ch&15];
            else out<<static_cast<char>(ch);
        }
        out<<'"';
    }
    static void section(std::ostream& out,const char* name,const Sample& sample,Cut a,Cut b) {
        out<<",\""<<name<<"\":";
        if(sample.measured(a,b))out<<sample.duration(a,b);else out<<"null";
    }
    static void sampleJson(std::ostream& out,const Sample& sample) {
        if(!sample.valid){out<<"null";return;}
        out<<"{\"cycle\":"<<sample.cycle<<",\"t_s\":"<<sample.time
            <<",\"complete\":"<<(sample.complete?"true":"false")
            <<",\"clock_anchor_reset\":"<<(sample.anchorReset?"true":"false")
            <<",\"previous_clock_anchor_reset\":"<<(sample.previousAnchorReset?"true":"false")
            <<",\"raw_dt_ms\":"<<sample.rawDtMs<<",\"control_dt_ms\":"<<sample.controlDtMs
            <<",\"waited\":"<<(sample.waited?"true":"false")
            <<",\"planned_sleep_ms\":"<<sample.plannedSleepMs
            <<",\"sleep_elapsed_ms\":"<<sample.sleepMs
            <<",\"sleep_entry_late_ms\":"<<sample.entryLateMs
            <<",\"wake_deadline_late_ms\":"<<sample.wakeLateMs
            <<",\"wake_extra_ms\":"<<sample.wakeExtraMs
            <<",\"before_sleep_ms\":"<<sample.beforeSleepMs;
        section(out,"requests_ms",sample,Start,RequestsEnd);
        section(out,"control_ms",sample,RequestsEnd,ControlEnd);
        section(out,"serial_exchange_ms",sample,ControlEnd,ExchangeEnd);
        section(out,"feedback_ms",sample,ExchangeEnd,FeedbackEnd);
        section(out,"core_work_ms",sample,Start,FeedbackEnd);
        section(out,"support_readiness_ms",sample,FeedbackEnd,CsvBegin);
        section(out,"csv_ms",sample,CsvBegin,CsvEnd);
        section(out,"post_csv_ms",sample,CsvEnd,ConsoleBegin);
        section(out,"console_ms",sample,ConsoleBegin,End);
        section(out,"cycle_work_ms",sample,Start,End);
        out<<'}';
    }
};
} // namespace r4
