// 功能与用途：自动化回归：检查控制器的有界异步CSV队列、写入失败和退出落盘，用于板端或隔离测试环境中的功能验证。
// Synthetic sinks/scheduling only. No motors, ports, services or OS RT changes.
#include "../async_csv.hpp"
#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <iostream>
#include <vector>
namespace {
using namespace r4;
void require(bool yes,const char* message){if(!yes)throw std::runtime_error(message);}
void waitFor(const std::function<bool()>& ready) {
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(2);
    while(!ready()) {
        require(std::chrono::steady_clock::now()<deadline,"synthetic worker timeout");
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}
std::atomic<int> schedulingSetCalls{0},schedulingSetError{0};
thread_local int fakePolicy=SCHED_RR,fakePriority=10;
int fakeGet(int& policy,int& priority)noexcept {policy=fakePolicy;priority=fakePriority;return 0;}
int fakeSet(int policy,int priority)noexcept {
    schedulingSetCalls.fetch_add(1);if(schedulingSetError.load())return EPERM;
    fakePolicy=policy;fakePriority=priority;return 0;
}
const SchedulingApi fakeScheduling{fakeGet,fakeSet};
struct State {
    std::atomic<bool> blocked{false},entered{false};
    std::atomic<int> begins{0};
    bool beginOk=true,writeOk=true,summaryOk=true,finishOk=true;
    std::vector<CsvFrame> frames;
    std::string summary;
    std::thread::id beginThread,frameThread,summaryThread,finishThread;
};
class FakeSink final:public CsvSink {
    std::shared_ptr<State> state_;
public:
    explicit FakeSink(std::shared_ptr<State> state):state_(std::move(state)){}
    bool begin()override {state_->beginThread=std::this_thread::get_id();++state_->begins;return state_->beginOk;}
    bool frame(const CsvFrame& frame)override {
        state_->frameThread=std::this_thread::get_id();state_->entered.store(true);
        while(state_->blocked.load())std::this_thread::sleep_for(std::chrono::milliseconds(1));
        if(!state_->writeOk)return false;
        state_->frames.push_back(frame);return true;
    }
    bool summary(std::string_view text)override {
        state_->summaryThread=std::this_thread::get_id();state_->summary.assign(text.data(),text.size());return state_->summaryOk;
    }
    bool finish()override {state_->finishThread=std::this_thread::get_id();return state_->finishOk;}
};
struct Unblock {
    std::shared_ptr<State> state;
    ~Unblock(){state->blocked.store(false);}
};
CsvFrame fixture() {
    CsvFrame f;f.time=.25;f.rawDtMs=10.125;f.workMs=4.5;f.sourceIndex=570;f.progressScale=1;
    f.state.assign("CSV");f.phase.assign("lift");f.gait.assign("R5_1");f.gateKind.assign("none");
    f.gateReason.assign("stable_dwell");f.sourcePhase.assign("lift");f.stageKind.assign("body_done_before_lift");
    f.gateElapsed=.5;f.gateStable=.3;f.gateCount=2;f.controlDtMs=10;f.stageRun=7;f.stageGate=8;f.manualActive=true;
    auto& a=f.axes[0];a.motorId=2;a.q=.1;a.qRef=.2;a.dq=.3;a.dqRef=.4;a.kp=20;a.kd=.4;
    a.tauSource=.5;a.tauLoad=-2;a.predicted=3.5;a.feedback=3.25;a.driverC=31;a.windingC=32;
    a.error=5.75;a.velocityError=6.5;a.integralState.assign("dynamic_freeze");a.integralDelta=.05;
    a.integralLimit=6;a.budget=10;a.headroom=6.5;a.feedbackHeadroom=6.75;a.supportAge=1.25;
    a.sourceDq=.45;a.wireTau=-1.5;a.wireKp=20;a.wireKd=.4;a.relocking=true;a.rigidity=.5;a.releaseOrigin=.6;
    a.channelAvailable=true;a.fresh=true;return f;
}
void formatPreservesLegacyColumns() {
    std::ostringstream out;out<<std::setprecision(12);writeCsvFrame(out,fixture());
    const std::string expected=
        "0.25,10.125,4.5,CSV,lift,570,1,2,1,0.1,0.2,0.3,0.4,20,0.4,0.5,-2,3.5,3.25,0,1,31,32,R5_1,"
        "5.75,6.5,dynamic_freeze,0.05,6,10,6.5,6.75,1.25,0,none,stable_dwell,0.5,0.3,lift,0.45,2,-1.5,20,0.4,"
        "0,0,0,1,0.5,0.6,1,0,1,1,10,7,8,body_done_before_lift";
    std::istringstream rows(out.str());std::string line;require(bool(std::getline(rows,line))&&line==expected,"legacy CSV first row changed");
    int count=1;while(std::getline(rows,line))++count;require(count==16,"CSV must retain all sixteen rows per cycle");
    const std::string header=hardwareCsvHeader;
    require(std::count(header.begin(),header.end(),',')==57,"legacy CSV column count changed");
}
void blockedWriterDoesNotBlockProducerAndOwnsSnapshots() {
    auto state=std::make_shared<State>();state->blocked=true;
    AsyncCsvLog log(std::make_unique<FakeSink>(state),8,fakeScheduling);Unblock guard{state};
    auto frame=fixture();require(log.submit(frame),"first frame rejected");waitFor([&]{return state->entered.load();});
    // No one unblocks the sink until ALL submissions/summary have returned.
    // A producer that waits for file I/O would hang and fail the CTest timeout.
    for(int i=1;i<6;++i){frame.sourceIndex=570+i;require(log.submit(frame),"blocked sink prevented enqueue");}
    require(log.requestSummary("fault snapshot\n"),"summary producer blocked/rejected");
    frame.state.assign("MUTATED");frame.axes[0].q=999;
    require(log.stats().queued==6,"in-flight slot not protected");
    state->blocked=false;log.finish();const auto stats=log.stats();
    require(stats.complete()&&stats.accepted==6&&stats.streamed==6&&!stats.queued,"drain lost accepted records");
    require(stats.workerVerified&&stats.workerPolicy==SCHED_OTHER&&stats.workerPriority==0,"inherited RR policy not reset");
    require(state->summary=="fault snapshot\n"&&stats.summaryWritten==1,"fault summary not written");
    const auto main=std::this_thread::get_id();
    require(state->beginThread!=main&&state->frameThread!=main&&state->summaryThread!=main&&state->finishThread!=main,"producer performed sink I/O");
    for(int i=0;i<6;++i){require(state->frames[i].sourceIndex==std::size_t(570+i),"record order changed");require(state->frames[i].axes[0].q==.1,"snapshot references live state");}
}
void fullQueueIsVisibleAndAcceptedFramesDrain() {
    auto state=std::make_shared<State>();state->blocked=true;
    AsyncCsvLog log(std::make_unique<FakeSink>(state),4,fakeScheduling);Unblock guard{state};auto frame=fixture();
    require(log.submit(frame),"initial submit failed");waitFor([&]{return state->entered.load();});
    for(int i=1;i<4;++i){frame.sourceIndex=570+i;require(log.submit(frame),"queue filled early");}
    require(!log.submit(frame)&&log.error()==CsvError::QueueFull,"full queue hidden or overwrote a record");
    log.skippedCycle();require(log.requestSummary("queue_full\n"),"fault summary unavailable after overflow");
    state->blocked=false;log.finish();const auto stats=log.stats();
    require(stats.accepted==4&&stats.streamed==4&&stats.rejected==1&&stats.skipped==1&&!stats.complete(),"overflow accounting incorrect");
    require(state->frames.size()==4&&state->frames.back().sourceIndex==573,"accepted tail was discarded");
}
void wrapAndErrorReporting() {
    auto state=std::make_shared<State>();AsyncCsvLog log(std::make_unique<FakeSink>(state),4,fakeScheduling);
    auto frame=fixture();
    for(int i=0;i<20;++i){frame.sourceIndex=i;require(log.submit(frame),"wrap submit failed");waitFor([&]{return log.stats().streamed==std::uint64_t(i+1);});}
    log.finish();require(log.stats().complete()&&state->frames.size()==20,"wrap/drain incomplete");
    for(int i=0;i<20;++i)require(state->frames[i].sourceIndex==std::size_t(i),"wrap reordered data");
    for(int mode=0;mode<3;++mode) {
        auto failure=std::make_shared<State>();failure->writeOk=mode!=0;failure->summaryOk=mode!=1;failure->finishOk=mode!=2;
        AsyncCsvLog failed(std::make_unique<FakeSink>(failure),4,fakeScheduling);
        if(mode==1){require(failed.requestSummary("test"),"summary not queued");waitFor([&]{return failed.failed();});}
        else {require(failed.submit(frame),"failure frame not queued");if(mode==0)waitFor([&]{return failed.failed();});}
        failed.finish();const auto stats=failed.stats();
        require(stats.error==(mode==0?CsvError::CsvWrite:mode==1?CsvError::SummaryWrite:CsvError::Flush)&&!stats.complete(),"sink failure hidden");
        if(mode==0)require(stats.queued==1&&stats.streamed==0,"failed frame claimed written");
    }
}
void summaryMailboxDoesNotOverwritePendingText() {
    auto state=std::make_shared<State>();state->blocked=true;
    AsyncCsvLog log(std::make_unique<FakeSink>(state),4,fakeScheduling);Unblock guard{state};
    require(log.submit(fixture()),"mailbox fixture rejected");waitFor([&]{return state->entered.load();});
    require(log.requestSummary("first"),"first summary rejected");
    require(!log.requestSummary("second")&&log.error()==CsvError::SummaryBusy,"pending summary silently overwritten");
    state->blocked=false;log.finish();
    require(state->summary=="first"&&log.stats().summaryWritten==1&&!log.stats().complete(),"summary failure accounting incorrect");
}
void textAndStartupFailure() {
    CsvText<4> text;require(text.assign("1234")&&!text.assign("12345"),"oversized text silently truncated");
    auto state=std::make_shared<State>();
    {AsyncCsvLog log(std::make_unique<FakeSink>(state),4,fakeScheduling);log.rejectText();log.finish();require(log.stats().rejected==1&&log.error()==CsvError::TextTooLong,"text rejection hidden");}
    {AsyncCsvLog log(std::make_unique<FakeSink>(state),4,fakeScheduling);require(!log.requestSummary(std::string(AsyncCsvLog::summaryCapacity+1,'x')),"oversized summary accepted");log.finish();require(log.error()==CsvError::SummaryTooLong,"summary rejection hidden");}
    state=std::make_shared<State>();state->beginOk=false;bool rejected=false;
    try {AsyncCsvLog log(std::make_unique<FakeSink>(state),4,fakeScheduling);}catch(const std::runtime_error&){rejected=true;}
    require(rejected&&state->begins==1,"log open failure silently accepted");
    state=std::make_shared<State>();schedulingSetError=EPERM;rejected=false;
    try {AsyncCsvLog log(std::make_unique<FakeSink>(state),4,fakeScheduling);}catch(const std::runtime_error&){rejected=true;}
    schedulingSetError=0;require(rejected&&state->begins==0,"worker scheduling failure enabled logging");
}
void realTemporaryFileLayout() {
    char pattern[]="/tmp/r5-async-csv-XXXXXX";char* folder=::mkdtemp(pattern);require(folder,"mkdtemp failed");
    struct Cleanup {std::filesystem::path path;~Cleanup(){std::error_code error;std::filesystem::remove(path/"run.csv",error);std::filesystem::remove(path/"run.csv.session.txt",error);std::filesystem::remove(path,error);}} cleanup{folder};
    const auto path=cleanup.path/"run.csv";
    AsyncCsvLog log(std::make_unique<CsvFileSink>(path.string()),8,fakeScheduling);
    require(log.submit(fixture()),"file frame rejected");require(log.requestSummary("outcome=fault_hold\n"),"file summary rejected");log.finish();
    require(log.stats().complete(),"temporary file flush failed");
    std::ifstream csv(path);std::string line;int rows=0;std::getline(csv,line);require(line+'\n'==hardwareCsvHeader,"file header changed");
    while(std::getline(csv,line))++rows;
    require(rows==16,"file rows missing");
    std::ifstream summary(path.string()+".session.txt");std::getline(summary,line);require(line=="outcome=fault_hold","file summary missing");
}
}
int main() {
    try {formatPreservesLegacyColumns();blockedWriterDoesNotBlockProducerAndOwnsSnapshots();
        fullQueueIsVisibleAndAcceptedFramesDrain();wrapAndErrorReporting();summaryMailboxDoesNotOverwritePendingText();
        textAndStartupFailure();realTemporaryFileLayout();
        std::cout<<"async CSV synthetic checks passed\n";return 0;
    }catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}
}
