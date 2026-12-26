// 功能与用途：自动化回归：检查控制器的控制周期耗时和异常周期快照，用于板端或隔离测试环境中的功能验证。
// Synthetic timestamps only. No controller, serial ports, sleeps or motor I/O.
#include "../cycle_timing.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
using r4::CycleTimingProbe;
namespace {
void require(bool yes,const char* message){if(!yes)throw std::runtime_error(message);}
bool near(double a,double b){return std::abs(a-b)<1e-8;}
void finishNormal(CycleTimingProbe& probe,double start,double csvEndOffset=.0035) {
    probe.mark(CycleTimingProbe::RequestsEnd,start+.0001);
    probe.mark(CycleTimingProbe::ControlEnd,start+.0002);
    probe.mark(CycleTimingProbe::ExchangeEnd,start+.0029);
    probe.mark(CycleTimingProbe::FeedbackEnd,start+.0030);
    probe.mark(CycleTimingProbe::CsvBegin,start+.0031);
    probe.mark(CycleTimingProbe::CsvEnd,start+csvEndOffset);
    probe.mark(CycleTimingProbe::ConsoleBegin,start+csvEndOffset+.0002);
    probe.finish(start+csvEndOffset+.0005);
}
void delayedWakeAndFrozenEvidence() {
    CycleTimingProbe probe;
    probe.prepareWait(0,.01,true);probe.begin(0,0,.01);finishNormal(probe,0);
    probe.prepareWait(.0041,.01,false);probe.begin(.032,.032,.032);
    probe.note("gap",.032,"WAIT","WAIT",0,0,0);
    require(probe.gaps()==1&&probe.seen()==1,"gap/event counters missing");
    const auto& before=probe.event(0);
    require(before.previous.complete,"previous complete cycle was not retained");
    require(near(before.previous.duration(CycleTimingProbe::CsvBegin,CycleTimingProbe::CsvEnd),.4),"normal CSV interval changed");
    require(near(before.current.plannedSleepMs,5.9)&&near(before.current.sleepMs,27.9),"sleep measurements mixed");
    require(near(before.current.entryLateMs,0)&&near(before.current.wakeExtraMs,22),"wake delay attributed to prior work");
    require(!before.current.complete,"in-progress event reported complete");
    finishNormal(probe,.032);
    require(probe.event(0).current.complete,"fault cycle not finalized in memory");
    const auto firstTime=probe.event(0).time;
    const auto firstRaw=probe.event(0).current.rawDtMs;
    probe.prepareWait(.0361,.042,false);probe.begin(.042,.042,.01);finishNormal(probe,.042);
    require(probe.event(0).time==firstTime&&probe.event(0).current.rawDtMs==firstRaw,"later cycle overwrote first event");
}
void slowCsvIsNotMisreportedAsOnlyWakeDelay() {
    CycleTimingProbe probe;
    probe.prepareWait(0,.01,true);probe.begin(0,0,.01);finishNormal(probe,0,.0281);
    probe.prepareWait(.0287,.01,false);probe.begin(.032,.032,.032);
    probe.note("gap",.032,"WAIT","WAIT",0,0,0);
    const auto& event=probe.event(0);
    require(near(event.previous.duration(CycleTimingProbe::CsvBegin,CycleTimingProbe::CsvEnd),25),"slow CSV not visible");
    require(near(event.current.plannedSleepMs,0)&&near(event.current.entryLateMs,18.7),"late sleep entry lost");
    require(near(event.current.wakeExtraMs,3.3),"late entry counted again as wake delay");
    finishNormal(probe,.032);
    probe.prepareWait(.036,.042,false);probe.begin(.042,.042,.01);probe.finish(.043,false);
    const auto totals=probe.totalsJson();
    require(totals.find("\"complete\":2,\"work_over_10ms\":1,")!=std::string::npos,"counted partial cycle");
    require(totals.find("\"peak_interval_ms\":32,")!=std::string::npos,"interval peak missing");
    require(totals.find("\"peak_work_ms\":28.6,")!=std::string::npos,"work peak lost");
    require(totals.find("\"peak_serial_ms\":2.7,")!=std::string::npos,"exchange peak lost");
}
void boundedEventsAndPartialException() {
    CycleTimingProbe probe;
    probe.prepareWait(0,.01,true);probe.begin(0,0,.01);
    probe.mark(CycleTimingProbe::RequestsEnd,.001);
    for(int i=0;i<10;++i)probe.note("ordinary fault",.001,"WAIT","WAIT",0,0,0);
    require(probe.seen()==10&&probe.stored()==4&&probe.gaps()==0,"ordinary faults confused with deadline gaps");
    probe.finish(.002,false);
    require(!probe.last().complete&&probe.last().anchorReset,"partial exception cycle not identified");
    require(probe.json().find("\"serial_exchange_ms\":null")!=std::string::npos,"missing stage reported as measured zero");
    probe.prepareWait(.0021,.012,false);probe.begin(.012,.012,.01);
    require(probe.event(0).ordinal==1,"first event overwritten on overflow");
    finishNormal(probe,.012);
    require(probe.last().previousAnchorReset,"exception clock reset lost");
    // An error before begin() must not attach the old cycle as a new fault cycle.
    CycleTimingProbe early;
    early.prepareWait(0,.01,true);early.note("wait failed",0,"ENABLE","ENABLE",0,0,0);
    require(early.json().find("\"fault_cycle\":null")!=std::string::npos,"pre-begin fault misattributed");
}
void boundedUtf8AndJson() {
    CycleTimingProbe probe;
    probe.prepareWait(0,.01,true);probe.begin(0,0,.01);finishNormal(probe,0);
    for(int i=0;i<8;++i)probe.note(std::string(1000,'\x01'),.004,std::string(100,'"'),std::string(100,'\\'),0,0,0);
    const auto text=probe.json();
    require(probe.event(0).reason.truncated&&text.find("\\u0001")!=std::string::npos,"JSON control characters not escaped");
    require(text.size()<16000,"timing status exceeded bounded payload budget");
    CycleTimingProbe utf8;
    utf8.prepareWait(0,.01,true);utf8.begin(0,0,.01);
    const std::string reason=std::string(159,'x')+"\xe4\xb8\xad";
    utf8.note(reason,0,"WAIT","WAIT",0,0,0);
    require(utf8.event(0).reason.size==159&&utf8.event(0).reason.truncated,"UTF-8 truncation split a codepoint");
}
}
int main() {
    try {
        delayedWakeAndFrozenEvidence();slowCsvIsNotMisreportedAsOnlyWakeDelay();
        boundedEventsAndPartialException();boundedUtf8AndJson();
        std::cout<<"cycle timing synthetic checks passed\n";return 0;
    } catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
