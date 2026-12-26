// 功能与用途：以有界队列将控制采样交给独立线程写CSV和退出摘要，减少磁盘写入对控制周期的阻塞。
#pragma once
#include "scheduler_trial.hpp"
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string_view>
#include <thread>
#include <type_traits>
#include <utility>

namespace r4 {
template<std::size_t N> struct CsvText {
    std::array<char,N> bytes{};
    std::size_t size=0;
    bool assign(std::string_view text)noexcept {
        if(text.size()>N){size=0;return false;}
        size=text.size();if(size)std::memcpy(bytes.data(),text.data(),size);return true;
    }
};
template<std::size_t N> inline std::ostream& operator<<(std::ostream& out,const CsvText<N>& text) {
    return out.write(text.bytes.data(),static_cast<std::streamsize>(text.size));
}
struct CsvAxis {
    int motorId=0,driverC=0,windingC=0;
    double q=0,qRef=0,dq=0,dqRef=0,kp=0,kd=0,tauSource=0,tauLoad=0,predicted=0,feedback=0,
        support=0,error=0,velocityError=0,integralDelta=0,integralLimit=0,budget=0,headroom=0,
        feedbackHeadroom=0,supportAge=0,sourceDq=0,wireTau=0,wireKp=0,wireKd=0,rigidity=0,releaseOrigin=0;
    CsvText<32> integralState;
    bool saturated=false,released=false,relocking=false,channelAvailable=false,fresh=false;
};
struct CsvFrame {
    double time=0,rawDtMs=0,workMs=0,progressScale=0,gateElapsed=0,gateStable=0,controlDtMs=0;
    std::size_t sourceIndex=0;
    int gateCount=0;
    unsigned long long stageRun=0,stageGate=0;
    bool supportGate=false,diagnosticTorque=false,manualActive=false,faultHold=false;
    CsvText<96> state,phase,gateKind,gateReason,sourcePhase,stageKind;
    CsvText<32> gait;
    std::array<CsvAxis,16> axes{};
};
static_assert(std::is_trivially_copyable<CsvFrame>::value,"CSV handoff must own fixed-size data");
static_assert(sizeof(CsvFrame)<=8192,"CSV preallocation must stay within eight MiB for 1024 cycles");
inline constexpr char hardwareCsvHeader[]=
    "t_s,dt_ms,work_ms,state,phase,source_index,channel,motor_id,joint,model_q_rad,q_ref_rad,model_dq_rad_s,dq_ref_rad_s,"
    "kp,kd,tau_source_nm,tau_load_nm,predicted_nm,feedback_nm,planned_support,progress_scale,driver_c,winding_c,gait,"
    "error_deg,velocity_error_deg_s,integral_state,integral_delta_nm,integral_limit_nm,budget_nm,budget_headroom_nm,"
    "feedback_headroom_nm,support_stable_age_s,support_gate,gate_kind,gate_reason,gate_elapsed_s,gate_stable_s,"
    "source_phase,source_dq_ref_rad_s,support_gate_count,wire_tau_nm,wire_kp,wire_kd,torque_saturated,diagnostic_torque_mode,"
    "joint_released,joint_relocking,joint_rigidity_scale,release_origin_rad,manual_diagnostic_active,"
    "runtime_fault_hold,channel_available,feedback_fresh,control_dt_ms,stage_run,stage_gate,stage_kind\n";
// Called only by the writer (and pure formatting tests), never by the servo loop.
inline void writeCsvFrame(std::ostream& out,const CsvFrame& frame) {
    for(int j=0;j<16;++j) {
        const auto& a=frame.axes[j];
        out<<frame.time<<','<<frame.rawDtMs<<','<<frame.workMs<<','<<frame.state<<','<<frame.phase<<','<<frame.sourceIndex<<','
            <<j/4+1<<','<<a.motorId<<','<<j+1<<','<<a.q<<','<<a.qRef<<','<<a.dq<<','<<a.dqRef<<','
            <<a.kp<<','<<a.kd<<','<<a.tauSource<<','<<a.tauLoad<<','<<a.predicted<<','<<a.feedback<<','<<a.support<<','
            <<frame.progressScale<<','<<a.driverC<<','<<a.windingC<<','<<frame.gait<<','<<a.error<<','<<a.velocityError<<','
            <<a.integralState<<','<<a.integralDelta<<','<<a.integralLimit<<','<<a.budget<<','<<a.headroom<<','
            <<a.feedbackHeadroom<<','<<a.supportAge<<','<<frame.supportGate<<','<<frame.gateKind<<','<<frame.gateReason<<','
            <<frame.gateElapsed<<','<<frame.gateStable<<','<<frame.sourcePhase<<','<<a.sourceDq<<','<<frame.gateCount<<','
            <<a.wireTau<<','<<a.wireKp<<','<<a.wireKd<<','<<a.saturated<<','<<frame.diagnosticTorque<<','
            <<a.released<<','<<a.relocking<<','<<a.rigidity<<','<<a.releaseOrigin<<','<<frame.manualActive<<','
            <<frame.faultHold<<','<<a.channelAvailable<<','<<a.fresh<<','<<frame.controlDtMs<<','
            <<frame.stageRun<<','<<frame.stageGate<<','<<frame.stageKind<<'\n';
    }
}
class CsvSink {
public:
    virtual ~CsvSink()=default;
    virtual bool begin()=0;
    virtual bool frame(const CsvFrame&)=0;
    virtual bool summary(std::string_view)=0;
    virtual bool finish()=0;
};
class CsvFileSink final:public CsvSink {
    std::string path_;
    std::ofstream out_;
public:
    explicit CsvFileSink(std::string path):path_(std::move(path)){}
    bool begin()override {out_.open(path_);out_<<hardwareCsvHeader<<std::setprecision(12);out_.flush();return bool(out_);}
    bool frame(const CsvFrame& data)override {writeCsvFrame(out_,data);return bool(out_);}
    bool summary(std::string_view text)override {
        std::ofstream out(path_+".session.txt");out.write(text.data(),static_cast<std::streamsize>(text.size()));
        out.flush();const bool good=bool(out);out.close();return good&&!out.fail();
    }
    bool finish()override {out_.flush();const bool good=bool(out_);out_.close();return good&&!out_.fail();}
};
enum class CsvError:int {None,QueueFull,TextTooLong,CsvWrite,SummaryBusy,SummaryTooLong,SummaryWrite,Flush,WorkerSetup,Open,WorkerException};
inline const char* csvErrorName(CsvError error)noexcept {
    switch(error) {
        case CsvError::None:return "none";case CsvError::QueueFull:return "queue_full";
        case CsvError::TextTooLong:return "snapshot_text_too_long";case CsvError::CsvWrite:return "csv_write_failed";
        case CsvError::SummaryBusy:return "summary_slot_busy";case CsvError::SummaryTooLong:return "summary_too_long";
        case CsvError::SummaryWrite:return "summary_write_failed";case CsvError::Flush:return "csv_flush_failed";
        case CsvError::WorkerSetup:return "worker_scheduling_failed";case CsvError::Open:return "csv_open_failed";
        default:return "writer_exception";
    }
}
struct CsvLogStats {
    std::uint64_t accepted=0,streamed=0,queued=0,highWater=0,rejected=0,skipped=0,summaryRequests=0,summaryWritten=0;
    std::uint64_t writerLastNs=0,writerMaxNs=0,flushNs=0;
    std::size_t capacity=0;
    CsvError error=CsvError::None;
    int workerPolicy=-1,workerPriority=0,setupError=0;
    bool workerVerified=false,finished=false,flushOk=false,summaryPending=false;
    bool complete()const noexcept {
        return finished&&flushOk&&error==CsvError::None&&accepted==streamed&&!rejected&&!skipped&&!summaryPending;
    }
};
// One producer (servo main thread), one consumer. Slots are preallocated and
// publication uses lock-free atomics. The producer never locks/notifies/waits.
class AsyncCsvLog {
public:
    static constexpr unsigned revision=1;
    static constexpr std::size_t defaultCapacity=1024,summaryCapacity=65536;
    explicit AsyncCsvLog(const std::string& path):AsyncCsvLog(std::make_unique<CsvFileSink>(path)){}
    explicit AsyncCsvLog(std::unique_ptr<CsvSink> sink,std::size_t capacity=defaultCapacity,SchedulingApi api={})
        :capacity_(checkedCapacity(capacity)),slots_(new CsvFrame[capacity_]),sink_(std::move(sink)),api_(api) {
        if(!sink_)throw std::runtime_error("invalid async CSV sink");
        worker_=std::thread([this]{run();});
        // Startup only, before the first enable/control cycle. No silent
        // fallback to a realtime/inherited policy or an unavailable log file.
        while(!started_.load(std::memory_order_acquire))std::this_thread::sleep_for(std::chrono::milliseconds(1));
        if(error()!=CsvError::None){finish();throw std::runtime_error(std::string("async CSV startup: ")+csvErrorName(error())+
                                                                   "; worker_setup_error="+std::to_string(setupError_.load()));}
    }
    ~AsyncCsvLog(){finish();}
    AsyncCsvLog(const AsyncCsvLog&)=delete;
    AsyncCsvLog& operator=(const AsyncCsvLog&)=delete;
    bool submit(const CsvFrame& frame)noexcept {
        if(error()!=CsvError::None||stop_.load(std::memory_order_relaxed)) {rejected_.fetch_add(1,std::memory_order_relaxed);return false;}
        const auto head=head_.load(std::memory_order_relaxed),tail=tail_.load(std::memory_order_acquire);
        if(head-tail>=capacity_){rejected_.fetch_add(1,std::memory_order_relaxed);fail(CsvError::QueueFull);return false;}
        slots_[head%capacity_]=frame;
        const auto depth=head-tail+1;
        if(depth>highWater_.load(std::memory_order_relaxed))highWater_.store(depth,std::memory_order_relaxed);
        head_.store(head+1,std::memory_order_release);return true;
    }
    void rejectText()noexcept {rejected_.fetch_add(1,std::memory_order_relaxed);fail(CsvError::TextTooLong);}
    void skippedCycle()noexcept {skipped_.fetch_add(1,std::memory_order_relaxed);}
    bool requestSummary(std::string_view text)noexcept {
        if(text.size()>summaryCapacity){fail(CsvError::SummaryTooLong);return false;}
        if(summaryReady_.load(std::memory_order_acquire)){fail(CsvError::SummaryBusy);return false;}
        if(stop_.load(std::memory_order_relaxed)){fail(CsvError::SummaryBusy);return false;}
        if(!text.empty())std::memcpy(summary_.data(),text.data(),text.size());
        summarySize_=text.size();
        summaryRequests_.fetch_add(1,std::memory_order_relaxed);
        summaryReady_.store(true,std::memory_order_release);return true;
    }
    CsvError error()const noexcept {return static_cast<CsvError>(error_.load(std::memory_order_acquire));}
    bool failed()const noexcept {return error()!=CsvError::None;}
    void finish() {
        stop_.store(true,std::memory_order_release);
        if(worker_.joinable())worker_.join(); // Owner calls only after motor STOP / before first enable.
    }
    CsvLogStats stats()const noexcept {
        CsvLogStats s;s.capacity=capacity_;s.accepted=head_.load(std::memory_order_acquire);
        const auto tail=tail_.load(std::memory_order_acquire);s.queued=s.accepted>=tail?s.accepted-tail:0;
        s.streamed=streamed_.load(std::memory_order_relaxed);s.highWater=highWater_.load(std::memory_order_relaxed);
        s.rejected=rejected_.load(std::memory_order_relaxed);s.skipped=skipped_.load(std::memory_order_relaxed);
        s.summaryRequests=summaryRequests_.load(std::memory_order_relaxed);s.summaryWritten=summaryWritten_.load(std::memory_order_relaxed);
        s.writerLastNs=writerLastNs_.load(std::memory_order_relaxed);s.writerMaxNs=writerMaxNs_.load(std::memory_order_relaxed);
        s.flushNs=flushNs_.load(std::memory_order_relaxed);s.error=error();
        s.workerPolicy=workerPolicy_.load(std::memory_order_relaxed);s.workerPriority=workerPriority_.load(std::memory_order_relaxed);
        s.setupError=setupError_.load(std::memory_order_relaxed);s.workerVerified=workerVerified_.load(std::memory_order_acquire);
        s.finished=finished_.load(std::memory_order_acquire);s.flushOk=flushOk_.load(std::memory_order_relaxed);
        s.summaryPending=summaryReady_.load(std::memory_order_acquire);return s;
    }
    std::string json()const {
        const auto s=stats();std::ostringstream out;
        out<<std::setprecision(12)<<"{\"revision\":"<<revision<<",\"capacity_cycles\":"<<s.capacity
            <<",\"frame_bytes\":"<<sizeof(CsvFrame)<<",\"accepted_cycles\":"<<s.accepted<<",\"streamed_cycles\":"<<s.streamed
            <<",\"queued_cycles\":"<<s.queued<<",\"high_water_cycles\":"<<s.highWater
            <<",\"rejected_cycles\":"<<s.rejected<<",\"skipped_after_disabled\":"<<s.skipped
            <<",\"error\":\""<<csvErrorName(s.error)<<"\",\"worker_policy\":\""<<(s.workerPolicy==SCHED_OTHER?"SCHED_OTHER":"UNKNOWN")
            <<"\",\"worker_priority\":"<<s.workerPriority<<",\"worker_verified\":"<<(s.workerVerified?"true":"false")
            <<",\"worker_setup_error\":"<<s.setupError<<",\"writer_last_ms\":"<<s.writerLastNs/1e6
            <<",\"writer_max_ms\":"<<s.writerMaxNs/1e6<<",\"flush_ms\":"<<s.flushNs/1e6
            <<",\"summary_requests\":"<<s.summaryRequests<<",\"summary_written\":"<<s.summaryWritten
            <<",\"summary_pending\":"<<(s.summaryPending?"true":"false")<<",\"finished\":"<<(s.finished?"true":"false")
            <<",\"flush_ok\":"<<(s.flushOk?"true":"false")<<",\"complete\":"<<(s.complete()?"true":"false")<<'}';
        return out.str();
    }
private:
    static std::size_t checkedCapacity(std::size_t value) {
        if(!value||value>defaultCapacity)throw std::runtime_error("invalid async CSV capacity");
        return value;
    }
    static_assert(std::atomic<std::uint64_t>::is_always_lock_free,"CSV handoff needs lock-free 64-bit atomics");
    static_assert(std::atomic<int>::is_always_lock_free&&std::atomic<bool>::is_always_lock_free,"CSV handoff must not use hidden locks");
    const std::size_t capacity_;
    std::unique_ptr<CsvFrame[]> slots_;
    std::unique_ptr<CsvSink> sink_;
    SchedulingApi api_;
    std::thread worker_;
    alignas(64) std::atomic<std::uint64_t> head_{0};
    alignas(64) std::atomic<std::uint64_t> tail_{0};
    std::atomic<std::uint64_t> streamed_{0},highWater_{0},rejected_{0},skipped_{0},summaryRequests_{0},summaryWritten_{0};
    std::atomic<std::uint64_t> writerLastNs_{0},writerMaxNs_{0},flushNs_{0};
    std::atomic<int> error_{0},workerPolicy_{-1},workerPriority_{0},setupError_{0};
    std::atomic<bool> started_{false},stop_{false},finished_{false},flushOk_{false},workerVerified_{false},summaryReady_{false};
    std::array<char,summaryCapacity> summary_{};
    std::size_t summarySize_=0;
    void fail(CsvError value)noexcept {int expected=0;error_.compare_exchange_strong(expected,static_cast<int>(value),std::memory_order_release,std::memory_order_relaxed);}
    static std::uint64_t nowNs()noexcept {
        return static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count());
    }
    bool setupWorker()noexcept {
        int policy=-1,priority=0;int error=api_.get(policy,priority);
        if(!error&&(policy!=SCHED_OTHER||priority!=0))error=api_.set(SCHED_OTHER,0);
        if(!error)error=api_.get(policy,priority);
        if(!error&&(policy!=SCHED_OTHER||priority!=0))error=EINVAL;
        workerPolicy_.store(policy,std::memory_order_relaxed);workerPriority_.store(priority,std::memory_order_relaxed);
        setupError_.store(error,std::memory_order_relaxed);
        workerVerified_.store(!error,std::memory_order_release);if(error)fail(CsvError::WorkerSetup);return !error;
    }
    void run()noexcept {
        try {
            if(!setupWorker()){started_.store(true,std::memory_order_release);finished_.store(true,std::memory_order_release);return;}
            if(!sink_->begin()){fail(CsvError::Open);started_.store(true,std::memory_order_release);finished_.store(true,std::memory_order_release);return;}
            started_.store(true,std::memory_order_release);
            bool csvUsable=true;
            for(;;) {
                bool work=false;
                if(summaryReady_.load(std::memory_order_acquire)) {
                    if(sink_->summary(std::string_view(summary_.data(),summarySize_)))summaryWritten_.fetch_add(1,std::memory_order_relaxed);
                    else fail(CsvError::SummaryWrite);
                    summaryReady_.store(false,std::memory_order_release);work=true;
                }
                const auto tail=tail_.load(std::memory_order_relaxed),head=head_.load(std::memory_order_acquire);
                if(csvUsable&&tail!=head) {
                    const auto before=nowNs();const bool good=sink_->frame(slots_[tail%capacity_]);const auto elapsed=nowNs()-before;
                    writerLastNs_.store(elapsed,std::memory_order_relaxed);
                    if(elapsed>writerMaxNs_.load(std::memory_order_relaxed))writerMaxNs_.store(elapsed,std::memory_order_relaxed);
                    if(good){streamed_.fetch_add(1,std::memory_order_relaxed);tail_.store(tail+1,std::memory_order_release);}
                    else {csvUsable=false;fail(CsvError::CsvWrite);}
                    work=true;
                }
                if(stop_.load(std::memory_order_acquire)&&!summaryReady_.load(std::memory_order_acquire)&&
                   (!csvUsable||tail_.load(std::memory_order_relaxed)==head_.load(std::memory_order_acquire)))break;
                if(!work)std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
            const auto before=nowNs();const bool good=sink_->finish();flushNs_.store(nowNs()-before,std::memory_order_relaxed);
            flushOk_.store(good,std::memory_order_relaxed);if(!good)fail(CsvError::Flush);
        } catch(...) {fail(CsvError::WorkerException);}
        started_.store(true,std::memory_order_release);finished_.store(true,std::memory_order_release);
    }
};
} // namespace r4
