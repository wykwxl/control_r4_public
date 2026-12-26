// 功能与用途：R4/R5共用的电机常驻执行器，处理回零、100Hz控制、分段许可、通信、日志和故障保持。
#include "support.hpp"
#include "home_recovery.hpp"
#include "startup_j6.hpp"
#include "joint_diagnostic.hpp"
#include "runtime_fault.hpp"
#include "cycle_timing.hpp"
#include "scheduler_trial.hpp"
#include "async_csv.hpp"
#include "r5_stages.hpp"
#include "r5_biped_stages.hpp"
#include "servo_ipc.hpp"
#include "stick_step.hpp"
#include <atomic>
#include <csignal>
#include "r5_motor_stop.hpp"
#include <cstdlib>
#include <filesystem>
#include <future>
#include <optional>

using namespace r4;
namespace {
std::atomic<bool> running{true};
bool motorStopLatched() noexcept {
    return r5Backend && r5MotorStopLatched();
}
void signalHandler(int){running=false;}
double seconds(){return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();}
std::string jsonString(const std::string& s){std::string o="\"";for(char x:s){if(x=='\\'||x=='\"')o+='\\';if(x=='\n'){o+="\\n";continue;}o+=x;}return o+'\"';}
std::string jsonArray(const Joints& a){return '['+joined(a)+']';}
// Read-only trace of one command calculation. Keep its input feedback separate
// from the newer feedback received after exchangeLive and from gate transitions.
struct ControlSample {
    bool valid=false;
    double time=0;
    std::size_t sourceIndex=0;
    unsigned long long stageRun=0,stageGate=0;
    std::string phase;
    Joints q{},dq{},qRef{},dqRef{},kp{},kd{},bias{},source{},demand{};
    JointMask fresh{};
    void capture(const Reference& ref,const Replies& feedback,const Servo& servo,const Config& c,
                 const JointMask& inputFresh,double elapsed,std::size_t index,
                 unsigned long long run,unsigned long long gate) {
        time=elapsed;sourceIndex=index;stageRun=run;stageGate=gate;phase=ref.phase;
        q=modelPosition(feedback,c);qRef=ref.q;dqRef=ref.dq;fresh=inputFresh;
        kp=servo.wireKp;kd=servo.wireKd;bias=servo.bias;demand=servo.predicted;
        for(int j=0;j<16;++j) {
            dq[j]=c.sign[j]*feedback[j].speedRadS;
            source[j]=servo.wireTorque[j]-servo.bias[j];
        }
        valid=true;
    }
    std::string json()const {
        if(!valid)return "null";
        Joints p{},d{};
        for(int j=0;j<16;++j){p[j]=kp[j]*(qRef[j]-q[j]);d[j]=kd[j]*(dqRef[j]-dq[j]);}
        std::ostringstream s;s<<std::setprecision(12)<<"{\"revision\":1,\"t_s\":"<<time
            <<",\"source_index\":"<<sourceIndex<<",\"stage_run\":"<<stageRun<<",\"stage_gate\":"<<stageGate
            <<",\"phase\":"<<jsonString(phase)<<",\"model_q_rad\":"<<jsonArray(q)
            <<",\"q_ref_rad\":"<<jsonArray(qRef)<<",\"model_dq_rad_s\":"<<jsonArray(dq)
            <<",\"dq_ref_rad_s\":"<<jsonArray(dqRef)<<",\"kp\":"<<jsonArray(kp)<<",\"kd\":"<<jsonArray(kd)
            <<",\"p_nm\":"<<jsonArray(p)<<",\"d_nm\":"<<jsonArray(d)
            <<",\"tau_load_nm\":"<<jsonArray(bias)<<",\"tau_source_nm\":"<<jsonArray(source)
            <<",\"predicted_nm\":"<<jsonArray(demand)<<",\"feedback_fresh\":["<<joined(fresh)<<"]}";
        return s.str();
    }
};
struct Options {
    std::string action,config=IM6014_DEFAULT_CONFIG,socket,log,trajectory,gait;
    std::string roundStarts,motorDirection;
    int motorCycles=1;
    double duration=0,countdown=3;
    int steps=0,schedulerPriority=0;
};
int stepCount(const std::string& text) {
    const double n=number(text);
    if(n<1||n>1000000||n!=std::floor(n))throw std::runtime_error("steps must be an integer in 1..1000000");
    return static_cast<int>(n);
}
JointMask jointSelection(const std::string& text,bool allowAll) {
    JointMask mask{};std::istringstream in(text);std::string token;int count=0;
    while(in>>token) {
        if(token=="all"&&allowAll&&count==0) {
            if(in>>token)throw std::runtime_error("all cannot be combined with joint numbers");
            mask.fill(true);return mask;
        }
        if(token.empty()||token.find_first_not_of("0123456789")!=std::string::npos)
            throw std::runtime_error("joint numbers must be integers in 1..16");
        const int j=stepCount(token)-1;
        if(j>=16||mask[j])throw std::runtime_error("choose distinct joints in 1..16");
        mask[j]=true;++count;
    }
    if(!count)throw std::runtime_error("choose at least one joint");
    return mask;
}
int trajectorySteps(const std::vector<Reference>& refs,const std::string& version="R4_1") {
    if(version=="R4_2"||version=="R4_2-1"||version=="R5_2"||version=="R5_2-1") {
        if(refs.empty())return 0;
        const double cycles=(refs.back().t-3.)/((version=="R4_2-1"||version=="R5_2")?8.:7.);
        return cycles>=1&&std::abs(cycles-std::round(cycles))<1e-6?static_cast<int>(std::round(cycles)):0;
    }
    int n=0;std::string previous;int swing=-1;
    for(const auto& r:refs){if(r.phase=="lift"&&(previous!="lift"||swing!=r.swing))++n;previous=r.phase;swing=r.swing;}
    return n;
}
Options options(int argc,char** argv) {
    Options o;o.action=argc>1?argv[1]:"help";
    // The service opt-in applies only to home startup; it must never obstruct
    // one-shot STOP or read-only validation/capability commands.
    const char* trial=o.action=="home"?std::getenv("IM6014_SCHEDULER_TRIAL_PRIORITY"):nullptr;
    std::string trialPriority=trial&&*trial?trial:"0";
    for(int i=2;i<argc;++i) {
        const std::string key=argv[i];if(++i>=argc)throw std::runtime_error(key+" needs a value");
        const std::string v=argv[i];
        if(key=="--config")o.config=v;else if(key=="--socket")o.socket=v;else if(key=="--log")o.log=v;
        else if(key=="--duration")o.duration=number(v);else if(key=="--countdown")o.countdown=number(v);
        else if(key=="--trajectory")o.trajectory=v;
        else if(key=="--motor-direction"&&o.action=="free-v3-check"&&(v=="forward"||v=="backward"))o.motorDirection=v;
        else if(key=="--motor-cycles"&&(o.action=="motor-check-forward"||o.action=="motor-check-backward")&&
                (v=="2"||v=="4"))o.motorCycles=std::stoi(v);
        else if(key=="--round-starts"&&(o.action=="free-check"||o.action=="free-v3-check"))o.roundStarts=v;
        else if(key=="--gait") {if(!gaitVersion(v))throw std::runtime_error("gait is not supported by this model family");o.gait=v;}
        else if(key=="--steps"||key=="--step")o.steps=stepCount(v);
        else if(key=="--scheduler-trial-priority")trialPriority=v;
        else throw std::runtime_error("unknown option: "+key);
    }
    if(o.countdown<0||o.duration<0)throw std::runtime_error("duration/countdown must be nonnegative");
    if((o.steps&&o.action!="run"&&o.action!="single-swing-check")||
       (!o.trajectory.empty()&&o.action!="run"&&o.action!="free-check"&&o.action!="free-v3-check"&&o.action!="single-swing-check"&&
        o.action!="motor-check-forward"&&o.action!="motor-check-backward"&&
        o.action!="turn30-v2-check-left"&&o.action!="turn30-v2-check-right"))
        throw std::runtime_error("steps/trajectory options require run or the matching read-only stage check");
    o.schedulerPriority=schedulerTrialPriority(trialPriority);
    if(o.schedulerPriority&&o.action!="home")
        throw std::runtime_error("scheduler trial is available only for home/WAIT startup");
    return o;
}
void countdown(double t){if(t>0)std::cout<<t<<"秒后执行；Ctrl+C取消。\n"<<std::flush;const auto end=seconds()+t;while(running&&seconds()<end)std::this_thread::sleep_for(std::chrono::milliseconds(20));if(!running)throw std::runtime_error("cancelled before serial access");}
void printRouting(const Config& c) {
    std::cout<<c.version<<" 四通道16轴，4Mbps/100Hz，共用硬件配置，模型角度PD+编码器误差负载补偿\n";
    for(int j=0;j<16;++j)std::cout<<label(j,c.ids[j])<<" port="<<c.ports[j/4]<<" sign="<<c.sign[j]<<" zero="<<c.zero[j]<<"rad\n";
    std::cout<<"标定 zero="<<c.calibrated<<" directions="<<c.directionsValid<<" limits="<<c.limitsValid
        <<"\n逐轴力矩预算Nm="<<joined(c.budget)<<"\n接触来源=轨迹计划阶段；没有实测机身姿态/接触，不运行在线IK或逆动力学。\n"
        <<"步态执行：原始运动样本100Hz逐样推进；仅在已校验的低速四腿计划支撑边界等待稳定，不跳样。\n"
        <<"支撑优化版本="<<supportControlRevision<<" 补偿死区="<<c.deadband/deg<<"deg 补偿上限=min("<<c.integralLimit<<",0.6*预算)Nm"
        <<" 变化率上限="<<c.integralSlew<<"Nm/s\n"
        <<"承重确认="<<c.supportGate<<" 误差<="<<c.gateError/deg<<"deg 速度<="<<c.gateSpeed/deg<<"deg/s"
        <<" 最少等待="<<c.gateMin<<"s 连续稳定="<<c.gateDwell<<"s 超时="<<c.gateTimeout<<"s；不是触地或机身姿态检测。\n"
        <<"16轴实机角度范围检查="<<(c.jointAngleLimits?"开启":"关闭；单关节/步态目标及反馈均不检查lower_deg/upper_deg")<<'\n'
        <<"回零角度限位已解除：home/start/service-start从当前反馈姿态平滑返回零位；"
        <<"回零到位前不开放正式运动，完成后沿用上述共用角度检查设置。\n";
    if(c.j10Trial!=J10Trial::Off)std::cout<<"R5_1分段J10试验="<<j10TrialName(c.j10Trial)<<'\n';
    if constexpr(r5Backend)std::cout<<"16轴启动保护 v3：使能前核验两帧STOP反馈，全部静止且圈数唯一才允许启动；不会修改标定。\n";
}
void stoppedCheck(Buses& bus,Config& c,bool calibrate) {
    Joints first{},sum{},drift{},speed{};Replies initial{},last{};
    for(int n=0;n<20;++n) {
        if(!running)throw std::runtime_error("STOP sampling interrupted");
        last=bus.exchange(bus.stopped());check(last,c,0);
        if(!n)initial=last;
        for(int j=0;j<16;++j) {
            if(!n)first[j]=last[j].outputRad;
            sum[j]+=last[j].outputRad;drift[j]=std::max(drift[j],std::abs(last[j].outputRad-first[j]));
            speed[j]=std::max(speed[j],std::abs(last[j].speedRadS));
            if(calibrate&&(drift[j]>.5*deg||speed[j]>.1))throw std::runtime_error(label(j,c.ids[j])+": zero calibration requires stationary joints");
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    for(int j=0;j<16;++j)std::cout<<label(j,c.ids[j])<<" STOP q="<<last[j].outputRad<<"rad v="<<last[j].speedRadS
        <<"rad/s tau="<<last[j].torqueNm<<"Nm drift="<<drift[j]/deg<<"deg T="<<last[j].driverC<<'/'<<last[j].windingC<<"C\n";
    if constexpr(r5Backend) {
        if(!calibrate&&c.calibrated&&c.directionsValid) {
            try {
                auto preview=c;
                for(int j=0;j<16;++j)
                    if(drift[j]>R5StartupTurns::maxDrift||speed[j]>R5StartupTurns::maxSpeed)
                        throw SafetyFault(label(j,c.ids[j])+": unstable STOP check; no enable");
                const R5StartupTurns turns(preview,initial,last);
                std::cout<<"R5_STARTUP_CHECK "<<turns.json()<<'\n';
            } catch(const SafetyFault& error) {
                std::cout<<"R5_STARTUP_REJECTED "<<error.what()<<'\n';
                throw;
            }
        }
    }
    if(calibrate) {
        for(int j=0;j<16;++j)c.zero[j]=sum[j]/20;
        c.entries["zero_rad"]=joined(c.zero);c.entries["zero_valid"]="true";
        const auto temporary=c.path+".tmp";
        std::ofstream out(temporary);for(const auto& [k,v]:c.entries)out<<k<<'='<<v<<'\n';out.close();
        if(!out)throw std::runtime_error("cannot save zero configuration");
        std::filesystem::copy_file(c.path,c.path+".before_zero",std::filesystem::copy_options::overwrite_existing);
        std::filesystem::rename(temporary,c.path);
        std::cout<<"已保存16轴编码器零位；方向与机械限位确认状态未改变。\n";
    }
}
void session(Buses& buses,Config c,const Options& o,const std::vector<Reference>& initialRefs,
             const MainThreadScheduler& scheduler) {
    auto refs=initialRefs;
    struct PreparedRun {std::vector<Reference> refs;SupportPlan support;R5StagePlan stages;std::string path,version;int steps;};
    R5StagePlan stagePlan;R5StageRun staged;bool stageSettled=false;
    auto bipedTiming=R5BipedTiming::Legacy;
    auto gatePlan=supportPlan(refs,c,c.version);
    std::future<PreparedRun> prepared;
    std::future<StickStep> incoming;
    std::vector<Reference> stickRows;
    std::string stickProfileName,stickToken;
    pairv3::Pose stickPose=pairv3::Home,stickNext=pairv3::Home;
    StickBias stickBias;
    bool stickClosing=false;
    bool stickSpeedReset=false;
    char stickKey='-';
    std::string activePath=o.trajectory.empty()?c.trajectory:o.trajectory,requestError,priorHoldState;
    std::string activeVersion=c.version;
    auto defaultTrajectory=[&](const std::string& version) {return version==c.entries.at("version")?c.entries.at("trajectory"):"trajectories/"+version+"/gait.csv";};
    int requestedSteps=trajectorySteps(refs,activeVersion),completedSteps=0;
    servo_ipc::Server server(o.socket);
    auto feedback=buses.exchange(buses.stopped());check(feedback,c,0);
    std::optional<R5StartupTurns> startup;
    if constexpr(r5Backend) {
        const auto firstStopped=feedback;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        if(!running)throw std::runtime_error("STOP sampling interrupted");
        feedback=buses.exchange(buses.stopped());check(feedback,c,0);
        try {
            startup.emplace(c,firstStopped,feedback);
        } catch(const SafetyFault& e) {
            std::cerr<<"R5_STARTUP_REJECTED "<<e.what()<<'\n';
            throw;
        }
        std::cout<<"R5_STARTUP "<<startup->json()<<'\n'<<std::flush;
    }
    Joints q=modelPosition(feedback,c);
    HomeReturnBounds homeReturn(q,c,o.action=="home");
    if(homeReturn.active())std::cout<<"HOME_RETURN angle_limits=disabled; soft-enable then return from current feedback to calibrated zero\n"<<std::flush;
    Servo servo(c);
    ControlSample controlSample;
    CycleTimingProbe cycleTiming;
    const auto stamp=std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
    const std::string path=o.log.empty()?"logs/hardware/" R4_RELEASE_NAME "/run_"+std::to_string(stamp)+".csv":o.log;
    const auto parent=std::filesystem::path(path).parent_path();if(!parent.empty())std::filesystem::create_directories(parent);
    AsyncCsvLog log(path);
    CsvFrame csvFrame;
    std::cout<<"日志="<<path<<"\n正常结束持续带力保持；终端命令 run/home/hold/status/stop。Ctrl+C撤力退出。\n"<<std::flush;
    std::cout<<"软使能：前0.25秒内允许STOP切换到FOC；16轴确认FOC后才进入回零/保持。\n"<<std::flush;
    std::string state="ENABLE",abortReason,input;
    Reference target;target.q=q;
    Reference lastValidated=target;
    RuntimeFaultHold fault;
    ChannelMask freshChannels{{true,true,true,true}};
    JointMask freshAxes{};freshAxes.fill(true);
    std::array<std::string,4> channelErrors{};
    bool ipcFailed=false,logDisabled=false,faultSummarySaved=false;
    double lastEnable=0;
    Joints from=q,goal{};
    double start=seconds(),previous=start,phaseStart=start,stable=0,ratio=0,lastWork=0,lastDt=.01,nextPrint=0;
    std::size_t index=0,sentIndex=0;
    bool motionCompleted=false,homeVerified=false,release=false,first=true,focConfirmed=false;
    const std::string stageSession=std::to_string(stamp)+"-"+std::to_string(::getpid());
    JointRelease manual;
    Joints rigidity=fullRigidity();
    int focReady=0;
    std::size_t resumeIndex=0,sourceSamples=0;
    double gateStart=0,gateElapsed=0,gateStable=0;
    double turnDeadline=0;
    // Non-empty only for a single explicitly requested, motor-only finite action.
    std::string motorOnce;
    int motorCycles=0,cycleWidth=0,settledCycles=0;
    // Cycle edges are the settled gates immediately before the next lift and
    // the final settled hold. Index/time refer to the existing continuous CSV.
    std::array<double,5> cycleTime{};
    std::array<std::size_t,5> cycleIndex{};
    auto markCycle=[&](double now) {
        if(!cycleWidth||!staged.gate||(staged.gate-1)%cycleWidth)return;
        const auto edge=(staged.gate-1)/cycleWidth;
        if(edge>=cycleTime.size()||edge>static_cast<unsigned>(motorCycles))return;
        cycleTime[edge]=now-start;
        cycleIndex[edge]=sentIndex;
        settledCycles=static_cast<int>(edge);
        if(edge)std::cout<<"R5_MOTOR_CYCLE run="<<staged.run<<" cycle="<<edge<<'/'<<motorCycles
            <<" first_index="<<cycleIndex[edge-1]+1<<" last_index="<<sentIndex
            <<" elapsed_s="<<cycleTime[edge]-cycleTime[edge-1]<<'\n'<<std::flush;
    };
    int gateCount=0;
    std::string gateKind="none",gateReason="none",sourcePhase="ENABLE";
    SupportReadiness readiness;
    unsigned long long jointRequestId=0,manualAppliedRequestId=0;
    auto idle=[&]() {return state=="WAIT"||state=="MOTION_HOLD"||state=="CURRENT_HOLD"||state=="MANUAL_RELEASE"||state=="MANUAL_HOLD"||state=="STAGE_COMPLETE";};
    const double duration=o.duration>0?o.duration:c.home;
    auto clearGate=[&]() {turnDeadline=0;gateElapsed=gateStable=0;gateKind=gateReason="none";readiness=SupportReadiness{};};
    auto noteFault=[&](const std::string& reason,double now) {
        cycleTiming.note(reason,now-start,state,target.phase,sentIndex,staged.run,staged.gate);
        staged.cancel();
        const bool changed=fault.note(reason,now,lastValidated,servo.load);
        target=fault.frozen;state="FAULT_HOLD";ratio=0;motionCompleted=false;
        requestError="runtime fault hold: "+fault.firstReason+"; motion frozen; reachable channels remain commanded; support on lost channels is unconfirmed";
        clearGate();
        if(changed)std::cerr<<"FAULT_HOLD: "<<reason<<"; no global STOP; no automatic reconnect or motion resume\n"<<std::flush;
    };
    auto begin=[&](const std::string& next,double now) {
        if(next=="RETURN_HOME") {
            homeReturn.begin();
            if(!stickProfileName.empty()){
                staged.clear();stickProfileName.clear();stickToken.clear();stickBias={};
            }
            if(!motorOnce.empty()){staged.clear();motorOnce.clear();}
            if(staged.singleSwing||staged.freeV3||(staged.biped&&turn30(bipedTiming)))staged.clear();
        }
        manual.active=false;
        from=target.q;goal=next=="BRIDGE"?refs.front().q:Joints{};
        state=next;phaseStart=now;stable=0;target.dq={};target.tau={};target.load={{1,1,1,1}};
        index=0;completedSteps=0;motionCompleted=false;homeVerified=false;
        sourceSamples=0;gateCount=0;clearGate();
    };
    auto startGate=[&](std::size_t next,double now,const char* kind) {
        // The plan validator admits only low-speed boundaries. Hold the exact
        // source position; zero only this inserted hold's velocity command.
        resumeIndex=next;state="SUPPORT_WAIT";target.dq={};ratio=0;
        gateStart=now;gateElapsed=gateStable=0;gateKind=kind;gateReason="settling";++gateCount;
        std::cout<<"SUPPORT_GATE start kind="<<gateKind<<" source_index="<<sentIndex<<"; joint feedback only, support continues\n"<<std::flush;
    };
    auto enterStageGate=[&](std::size_t next,double now,StageGate kind) {
        resumeIndex=next;staged.enter(kind);stageSettled=false;
        clearGate();gateStart=now;gateKind=std::string("stage_")+stageGateName(kind);++gateCount;
        target.dq={};target.tau={};ratio=0;
        // The independent pair path also settles its final endpoint before
        // reporting completion. Preserve the existing single-leg semantics.
        if(!motorOnce.empty()&&kind==StageGate::Complete)staged.active=true;
        motionCompleted=motorOnce.empty()&&kind==StageGate::Complete&&!staged.biped&&!staged.freePlan&&!staged.singleSwing;
        state=motionCompleted?"STAGE_COMPLETE":"STAGE_WAIT";
        std::cout<<"R5_STAGE session="<<stageSession<<" run="<<staged.run<<" gate="<<staged.gate<<" kind="<<stageGateName(kind)<<" source_index="<<sentIndex<<(motorOnce.empty()?"; explicit continuation required":"; motor-only automatic settling")<<"; no suction I/O\n"<<std::flush;
    };
    auto stageReady=[&]() {
        return staged.active&&staged.waiting&&state=="STAGE_WAIT"&&!fault.active&&
            (turnDeadline==0||seconds()<turnDeadline)&&
            gateElapsed>=c.gateMin&&gateStable>=c.gateDwell&&readiness.good(c)&&
            std::all_of(freshAxes.begin(),freshAxes.end(),[](bool x){return x;});
    };
    auto stickSpeedPending=[&](){
        return state=="STICK_READY"&&staged.gate>0&&stickProfileName.rfind("v4-",0)==0&&
            stickSpeedReset&&gateElapsed>=c.gateMin&&gateStable<c.gateDwell&&
            !stickClosing&&staged.active&&!fault.active&&focConfirmed&&focReady==16&&
            requestError.empty()&&!logDisabled&&!log.failed()&&stickBias.restored()&&
            readiness.gainsReady&&readiness.torqueReady&&readiness.error<=c.gateError&&
            std::isfinite(readiness.speed)&&
            std::all_of(freshAxes.begin(),freshAxes.end(),[](bool x){return x;});
    };
    auto stickReady=[&](){
        return !stickClosing&&staged.active&&!fault.active&&focConfirmed&&focReady==16&&
            gateElapsed>=c.gateMin&&gateStable>=c.gateDwell&&readiness.good(c)&&stickBias.restored()&&
            std::all_of(freshAxes.begin(),freshAxes.end(),[](bool v){return v;});
    };
    auto queueRunFile=[&](const std::string& path,int n,const std::string& version,bool segmented=false,bool biped=false,
                          bool leftRear=false,R5BipedTiming timing=R5BipedTiming::Legacy,const std::string& freeStarts={},
                          Pid70Trial pid70Trial=Pid70Trial::Baseline,bool singleSwing=false,bool freeV3=false,const std::string& once={},
                          const std::string& translation={}) {
        if(fault.active)return std::string("ERR runtime fault latched; current reachable support retained; do not resume a gait; support machine before explicit service-stop/start");
        if(!motorOnce.empty())return std::string("ERR home before changing a motor-only task");
        if(staged.active)return std::string("ERR staged run owns the motion; continue at its gate or explicitly hold to cancel");
        if(staged.freeV3&&!freeV3)return std::string("ERR V3 gains retained; explicitly home before changing profile");
        if(freeV3&&(!segmented||biped||leftRear||singleSwing||freeStarts.empty()||
                    pid70Trial!=Pid70Trial::Baseline||!freeV3ConfigReady(c)))
            return std::string("ERR incompatible V3 reference, gains, gate or trial");
        if(staged.singleSwing&&!singleSwing)return std::string("ERR single-swing task gains retained; explicitly home before selecting another profile");
        if(segmented&&(!r5Backend||version!=(biped?"R5_2-1":"R5_1")||!homeVerified||state!="WAIT"))return std::string("ERR staged start requires the matching R5 profile and completed HOME/WAIT");
        if(manual.homeRequired)return std::string("ERR lock all released joints, then finish home before starting a formal gait; current joint states retained");
        if(homeReturn.active())return std::string("ERR finish home before starting a gait; use home to resume or stop to release");
        if(!idle())return std::string("ERR controller busy; hold first to interrupt");
        if(prepared.valid())return std::string("ERR previous trajectory load still finishing");
        if(pid70Trial!=Pid70Trial::Baseline&&
           (!segmented||biped||leftRear||!freeStarts.empty()||n!=4||!pid70TrialConfigReady(c,pid70Trial)))
            return std::string("ERR PID70 trial requires four staged swings, selected joint swing Kp25/Kd0.4 and J10 trial off");
        if(singleSwing&&(!segmented||biped||leftRear||!freeStarts.empty()||pid70Trial!=Pid70Trial::Baseline||
                         n!=4||!singleSwingConfigReady(c)))
            return std::string("ERR single-swing requires four fixed-order swings and compatible P002/P003 gains, 20Nm budgets and J10 trial off");
        try {
            if(path.empty())throw std::runtime_error("trajectory path missing");
            if(!gaitVersion(version))throw std::runtime_error("gait is not supported by this model family");
            // Keep file parsing off the motor thread, including default-plan reloads.
            prepared=std::async(std::launch::async,[path,n,version,segmented,biped,leftRear,timing,freeStarts,pid70Trial,singleSwing,freeV3,once,translation,&c] {
                auto loaded=trajectory(path,c,version);const int count=biped?r5BipedCycles(loaded.size(),timing):trajectorySteps(loaded,version);
                if(n&&count!=n)throw std::runtime_error("trajectory step count does not match request");
                auto support=supportPlan(loaded,c,version);R5StagePlan stages;
                if(once=="forward"||once=="backward"){
                    stages=r5TranslationPlan(loaded,support,once,c,n);
                } else if(segmented)stages=biped?r5BipedStagePlan(loaded,c,count,timing):r5StagePlan(loaded,c,count,leftRear,freeStarts,singleSwing,freeV3,translation);
                else if(hasStageMarkers(loaded))throw std::runtime_error("staged references require the explicit stage-start protocol");
                if(pid70Trial!=Pid70Trial::Baseline)validatePid70Reference(loaded,c,pid70Trial);
                return PreparedRun{std::move(loaded),std::move(support),std::move(stages),path,version,count};
            });
            motorOnce=once;
            const bool pairMove=once=="forward"||once=="backward";
            const bool singleMove=once=="v3"&&(n==4||!translation.empty());
            cycleWidth=pairMove?2:singleMove?4:0;
            motorCycles=cycleWidth==4?n/4:cycleWidth==2?n:0;
            settledCycles=0;cycleTime={};cycleIndex={};
            if(segmented||!motorOnce.empty())staged.arm(biped,leftRear,!freeStarts.empty(),pid70Trial,singleSwing,freeV3);else staged.clear();
            bipedTiming=timing;
            requestError.clear();priorHoldState=state;state="PREPARE_RUN";
            target.dq={};target.tau={};ratio=0;motionCompleted=false;
            return std::string("OK accepted; loading ")+(n?"requested steps="+std::to_string(n):"configured default gait")+"; support continues";
        } catch(const std::exception& e){return std::string("ERR ")+e.what();}
    };
    // A live stick poll needs the current interlocks, not the telemetry
    // arrays or fault history. Initial admission still uses full status.
    auto stickStatus=[&]() {
        std::ostringstream s;
        s<<std::boolalpha<<"OK\n{\"stick_status_revision\":1,\"stick_step_revision\":1"
         <<",\"state\":"<<jsonString(state)<<",\"stage_session\":"<<jsonString(stageSession)
         <<",\"stage_run\":"<<staged.run<<",\"stage_gate\":"<<staged.gate
         <<",\"stage_active\":"<<staged.active<<",\"stick_profile\":"<<jsonString(stickProfileName)
         <<",\"stick_ready\":"<<(state=="STICK_READY"&&stickReady())
         <<",\"stick_speed_pending\":"<<stickSpeedPending()
         <<",\"fault_hold\":"<<fault.active<<",\"fault_reason\":"<<jsonString(fault.firstReason)
         <<",\"request_error\":"<<jsonString(requestError)<<",\"log_disabled\":"<<(logDisabled||log.failed())
         <<",\"foc_ready\":"<<focReady<<",\"foc_confirmed\":"<<focConfirmed
         <<",\"support_gate_enabled\":"<<c.supportGate<<",\"manual_diagnostic_active\":"<<manual.active
         <<",\"manual_home_required\":"<<manual.homeRequired
         <<",\"channel_available\":["<<joined(buses.available())<<"],\"feedback_fresh_channels\":["<<joined(freshChannels)
         <<"],\"feedback_fresh_axes\":["<<joined(freshAxes)<<"]}";
        return s.str();
    };
    auto status=[&]() {
        Joints actual{},reference{},torque{},compensation{},origin{},delta{};
        for(int j=0;j<16;++j){actual[j]=q[j]/deg;reference[j]=target.q[j]/deg;torque[j]=c.sign[j]*feedback[j].torqueNm;compensation[j]=servo.bias[j];origin[j]=manual.origin[j]/deg;delta[j]=(q[j]-manual.origin[j])/deg;}
        const int order[4]={0,3,1,2};
        const int firstLeg=staged.leftRear?r5StageLeftRearLeg:0;
        const int nextLeg=(staged.freePlan||staged.singleSwing) ?
            (staged.waiting&&resumeIndex<refs.size()?refs[resumeIndex].swing:-1) :
            (staged.kind==StageGate::Ready?firstLeg:staged.kind==StageGate::BeforeLift&&sentIndex<refs.size()?refs[sentIndex].swing:staged.kind==StageGate::Landed?order[completedSteps%4]:-1);
        const int pairGroup=staged.biped?r5BipedGroup(sentIndex,bipedTiming):-1;
        const int nextPair=staged.biped&&staged.active&&staged.waiting&&resumeIndex<refs.size()?r5BipedGroup(resumeIndex,bipedTiming):-1;
        std::ostringstream s;s<<std::setprecision(10)<<"{\"version\":"<<jsonString(activeVersion)<<",\"state\":"<<jsonString(state)
            <<",\"phase\":"<<jsonString(target.phase)<<",\"index\":"<<sentIndex<<",\"samples\":"<<(stickProfileName.empty()?refs.size():stickRows.size())
            <<",\"ready\":"<<((!fault.active&&!homeReturn.active()&&idle())?"true":"false")
            <<",\"home_verified\":"<<(homeVerified?"true":"false")<<",\"motion_completed\":"<<(motionCompleted?"true":"false")
            <<",\"home_angle_limits_disabled\":"<<(homeReturn.active()?"true":"false")
            <<",\"joint_angle_limits_enabled\":"<<(c.jointAngleLimits?"true":"false")
            <<",\"foc_ready\":"<<focReady<<",\"foc_confirmed\":"<<(focConfirmed?"true":"false")
            <<",\"support_control_revision\":"<<supportControlRevision
            <<",\"model_family\":"<<jsonString(r5Backend?"R5":"R4")<<",\"model_sha256\":\"" R4_MODEL_SHA "\""
            <<",\"joint_diagnostic_supported\":false,\"joint_diagnostic_saturation\":false,\"joint_request_id\":"<<jointRequestId
            <<",\"joint_release_supported\":true,\"joint_release_revision\":1,\"joint_release_ready\":"<<((!fault.active&&!homeReturn.active()&&(idle()||state=="MANUAL_LOCKING"))?"true":"false")
            <<",\"manual_applied_request_id\":"<<manualAppliedRequestId
            <<",\"manual_diagnostic_active\":"<<(manual.active?"true":"false")<<",\"manual_home_required\":"<<(manual.homeRequired?"true":"false")
            <<",\"released_joints\":["<<joined(manual.released)<<"],\"relocking_joints\":["<<joined(manual.relocking)<<']'
            <<",\"joint_rigidity_scale\":"<<jsonArray(rigidity)<<",\"release_origin_deg\":"<<jsonArray(origin)<<",\"release_delta_deg\":"<<jsonArray(delta)
            <<",\"relock_seconds\":"<<JointRelease::lockSeconds<<",\"diagnostic_torque_mode\":false,\"torque_demand_nm\":"<<jsonArray(servo.predicted)
            <<",\"torque_command_nm\":"<<jsonArray(servo.wireTorque)<<",\"torque_saturated\":["<<joined(servo.saturated)<<']'
            <<",\"wire_kp\":"<<jsonArray(servo.wireKp)<<",\"wire_kd\":"<<jsonArray(servo.wireKd)
            <<",\"control_sample\":"<<controlSample.json()
            <<",\"cycle_timing\":"<<cycleTiming.json()
            <<",\"cycle_totals\":"<<cycleTiming.totalsJson()
            <<",\"scheduler_trial\":"<<scheduler.json()
            <<",\"async_csv\":"<<log.json()
            <<",\"r5_single_leg_stages_supported\":"<<(r5Backend?"true":"false")<<",\"stage_control_revision\":"<<r5StageRevision
            <<",\"r5_biped_stages_supported\":"<<(r5Backend?"true":"false")<<",\"biped_stage_revision\":"<<r5BipedStageRevision
            <<",\"free_v3_revision\":"<<(r5Backend?r5FreeV3Revision:0)
            <<",\"free_v3_config_ready\":"<<(freeV3ConfigReady(c)?"true":"false")
            <<",\"free_v3_active\":"<<(staged.freeV3?"true":"false")
            <<",\"free_stage_revision\":"<<(r5Backend?r5FreeStageRevision:0)
            <<",\"stick_step_revision\":"<<(r5Backend?1:0)<<",\"motor_once_revision\":"<<(r5Backend?1:0)<<",\"turn30_revision\":"<<(r5Backend?2:0)
            <<",\"stick_status_revision\":"<<(r5Backend?1:0)
            <<",\"stick_profile\":"<<jsonString(stickProfileName)
            <<",\"stick_direction\":"<<jsonString(std::string(1,stickKey))
            <<",\"stick_ready\":"<<((state=="STICK_READY"&&stickReady())?"true":"false")
            <<",\"stick_speed_pending\":"<<(stickSpeedPending()?"true":"false")
            <<",\"motor_once_action\":"<<jsonString(motorOnce)
            <<",\"motor_cycles_revision\":"<<(r5Backend?1:0)
            <<",\"motor_cycles\":"<<(motorOnce.empty()?0:motorCycles)
            <<",\"motor_cycle\":"<<(motorOnce.empty()?0:std::min(motorCycles,settledCycles+1))
            <<",\"motor_cycles_completed\":"<<(motorOnce.empty()?0:settledCycles)
            <<",\"motor_last_cycle_s\":"<<(!motorOnce.empty()&&settledCycles?cycleTime[settledCycles]-cycleTime[settledCycles-1]:0.)
            <<",\"turn30_p002_match\":"<<(turn30Mismatch(c)?"false":"true")
            <<",\"turn30_remaining_s\":"<<std::max(0.,turnDeadline-seconds())
            <<",\"stage_profile\":"<<jsonString(!stickProfileName.empty()?"r5_stick":!motorOnce.empty()?"r5_motor_once":!staged.mode?"none":staged.biped&&turn30(bipedTiming)?"r5_turn30_v2":staged.biped?"r5_biped":staged.singleSwing?"r5_single_swing":staged.freePlan?"r5_free":"r5_single_leg")
            <<",\"r5_single_swing_revision\":"<<(r5Backend?r5SingleSwingRevision:0)
            <<",\"r5_single_swing_config_ready\":"<<(singleSwingConfigReady(c)?"true":"false")
            <<",\"single_swing_parameter_profile\":"<<jsonString(staged.singleSwing?"P003":"none")
            <<",\"stage_group\":"<<jsonString(r5BipedGroupName(pairGroup))<<",\"stage_next_group\":"<<jsonString(r5BipedGroupName(nextPair))
            <<",\"completed_groups\":"<<(staged.biped?r5BipedCompletedGroups(sentIndex,bipedTiming):0)
            <<",\"biped_timing\":"<<jsonString(!staged.biped?"none":bipedTimingName(bipedTiming))
            <<",\"stage_session\":"<<jsonString(stageSession)<<",\"stage_run\":"<<staged.run<<",\"stage_gate\":"<<staged.gate
            <<",\"stage_mode\":"<<(staged.mode?"true":"false")<<",\"stage_active\":"<<(staged.active?"true":"false")
            <<",\"stage_waiting\":"<<(staged.waiting?"true":"false")<<",\"stage_ready\":"<<(stageReady()?"true":"false")
            <<",\"stage_cancelled\":"<<(staged.cancelled?"true":"false")<<",\"stage_kind\":"<<jsonString(stageGateName(staged.kind))
            <<",\"stage_next_leg\":"<<nextLeg<<",\"stage_leg\":"<<(!stickProfileName.empty()?target.swing:sentIndex<refs.size()?refs[sentIndex].swing:-1)
            <<",\"stage_source_time_s\":"<<(sentIndex<refs.size()?refs[sentIndex].t:0)<<",\"stage_suction_automatic\":false"
            <<",\"run_steps_supported\":true,\"shared_r4_backend\":"<<(r5Backend?"false":"true")
            <<",\"shared_r5_backend\":"<<(r5Backend?"true":"false")<<",\"antifold_c_supported\":"<<(r5Backend?"false":"true")
            <<",\"supported_gaits\":"<<supportedGaitsJson
            <<",\"step_unit\":"<<jsonString(singleLegGait(activeVersion)?"single_leg_swings":"diagonal_cycles")
            <<",\"source_period_s\":"<<((activeVersion=="R4_2-1"||activeVersion=="R5_2")?8:(activeVersion=="R4_2"||activeVersion=="R5_2-1")?7:0)
            <<",\"config\":"<<jsonString(c.path)
            <<",\"default_trajectories\":"<<(r5Backend?
                std::string("{\"R5_1\":")+jsonString(defaultTrajectory("R5_1"))+",\"R5_2\":"+jsonString(defaultTrajectory("R5_2"))+",\"R5_2-1\":"+jsonString(defaultTrajectory("R5_2-1"))+"}":
                std::string("{\"R4_1\":")+jsonString(defaultTrajectory("R4_1"))+",\"R4_2\":"+jsonString(defaultTrajectory("R4_2"))+",\"R4_2-1\":"+jsonString(defaultTrajectory("R4_2-1"))+"}")
            <<",\"requested_steps\":"<<requestedSteps<<",\"completed_steps\":"<<completedSteps
            <<",\"trajectory_path\":"<<jsonString(activePath)<<",\"request_error\":"<<jsonString(requestError)
            <<",\"log\":"<<jsonString(path)<<",\"q_deg\":"<<jsonArray(actual)<<",\"target_deg\":"<<jsonArray(reference)
            <<",\"torque_nm\":"<<jsonArray(torque)<<",\"load_nm\":"<<jsonArray(compensation)
            <<",\"error_deg\":"<<maxError(target.q,q)/deg<<",\"dt_ms\":"<<lastDt*1000<<",\"work_ms\":"<<lastWork
            <<",\"trajectory_timing\":"<<jsonString(c.supportGate?"100hz_source_with_support_gates":"fixed_100hz")<<",\"progress_scale\":"<<ratio
            <<",\"support_gate_enabled\":"<<(c.supportGate?"true":"false")
            <<",\"support_gate_active\":"<<((state=="SUPPORT_WAIT"||state=="SUPPORT_BLOCKED")?"true":"false")
            <<",\"support_gate_count\":"<<gateCount<<",\"gate_kind\":"<<jsonString(gateKind)
            <<",\"gate_reason\":"<<jsonString(gateReason)<<",\"gate_elapsed_s\":"<<gateElapsed<<",\"gate_stable_s\":"<<gateStable
            <<",\"support_error_deg\":"<<readiness.error/deg<<",\"support_speed_deg_s\":"<<readiness.speed/deg
            <<",\"support_margin_nm\":"<<(std::isfinite(readiness.minMargin)?readiness.minMargin:0.)
            <<",\"source_phase\":"<<jsonString(sourcePhase)<<",\"source_samples_sent\":"<<sourceSamples
            <<",\"runtime_fault_hold_supported\":true,\"runtime_fault_policy_revision\":1"
            <<",\"fault_hold\":"<<(fault.active?"true":"false")<<",\"fault_reason\":"<<jsonString(fault.firstReason)
            <<",\"fault_last_reason\":"<<jsonString(fault.lastReason)<<",\"fault_count\":"<<fault.count
            <<",\"fault_since_s\":"<<(fault.active?fault.since-start:0.)
            <<",\"channel_available\":["<<joined(buses.available())<<"],\"feedback_fresh_channels\":["<<joined(freshChannels)<<']'
            <<",\"feedback_fresh_axes\":["<<joined(freshAxes)<<']'
            <<",\"channel_errors\":["<<jsonString(channelErrors[0])<<','<<jsonString(channelErrors[1])<<','<<jsonString(channelErrors[2])<<','<<jsonString(channelErrors[3])<<']'
            <<",\"fault_requires_explicit_restart\":"<<(fault.active?"true":"false")
            <<",\"critical_fault_global_stop\":true,\"log_disabled\":"<<((logDisabled||log.failed())?"true":"false")
            <<",\"contact_source\":\"planned_trajectory\",\"body_motion_observable\":false";
        if(c.j10Trial!=J10Trial::Off)s<<",\"r5_1_j10_trial\":"<<jsonString(j10TrialName(c.j10Trial));
        if constexpr(r5Backend)s<<",\"motor_estop_revision\":1";
        if(startup)s<<",\"startup_encoder_turn\":"<<startup->json(false);
        if constexpr(r5Backend) {
            s<<",\"r5_stage_left_rear_supported\":true,\"stage_left_rear\":"<<(staged.leftRear?"true":"false")
             <<",\"r5_pid70_trial_revision\":"<<r5Pid70TrialRevision
             <<",\"r5_pid70_trial_config_ready\":"<<(pid70TrialConfigReady(c,Pid70Trial::J6Bias75)?"true":"false")
             <<",\"r5_pid70_j2_trial_config_ready\":"<<(pid70TrialConfigReady(c,Pid70Trial::J2Bias75)?"true":"false")
             <<",\"r5_pid70_front_trial_config_ready\":"<<(pid70TrialConfigReady(c,Pid70Trial::FrontBias75)?"true":"false")
             <<",\"r5_pid70_three_leg_trial_config_ready\":"<<(pid70TrialConfigReady(c,Pid70Trial::ThreeLegBias)?"true":"false")
             <<",\"r5_pid70_three_leg_35_trial_config_ready\":"<<(pid70TrialConfigReady(c,Pid70Trial::ThreeLegBias35)?"true":"false")
             <<",\"stage_pid70_trial\":"<<jsonString(pid70TrialName(staged.pid70Trial))
             <<",\"j2_lift_bias_delta_nm\":"<<servo.j2LiftBiasDelta()
             <<",\"j6_lift_bias_delta_nm\":"<<servo.j6LiftBiasDelta()
             <<",\"j14_lift_bias_delta_nm\":"<<servo.j14LiftBiasDelta();
        }
        s<<'}';return s.str();
    };
    auto commandLine=[&](const std::string& text,double now) {
        if(text=="status")return std::string("OK\n")+status();
        if(r5Backend && text=="stick-status")return stickStatus();
        if(text=="stop"||text=="q"){staged.cancel();release=true;running=false;return std::string("OK stopping and releasing all channels");}
        if(fault.active) {
            if(text=="hold")return std::string("OK fault hold retained; reachable channels commanded; lost channels unconfirmed");
            return std::string("ERR runtime fault latched; motion/release/relock blocked; current reachable support retained; explicit stop/service-stop still available");
        }
        if(!schedulerTrialCommandAllowed(o.schedulerPriority,text))
            return std::string("ERR scheduler trial is stationary-only; only status/home/hold/stop allowed; service-stop and disable trial before gait or joint commands");
        const bool onceHold=text.rfind("motor-once-hold ",0)==0;
        if(onceHold&&(motorOnce.empty()||!staged.active||
           text!="motor-once-hold "+stageSession+" "+std::to_string(staged.run)))
            return std::string("ERR stale motor-only hold");
        if(text=="hold"||onceHold) {
            if(state=="ENABLE")return std::string("ERR soft-enable still confirming FOC; wait or stop");
            if(manual.active)return std::string("OK manual joint release/lock states retained; hold does not relock released joints");
            staged.cancel();requestError.clear();clearGate();state="CURRENT_HOLD";target.dq={};target.tau={};ratio=0;return std::string("OK hold last commanded pose; support continues");
        }
        if(text.rfind("stick-",0)==0) {
            std::istringstream args(text);
            std::string op,session,name,nonce,extra;
            unsigned long long run=0,gate=0;
            if(!r5Backend||!(args>>op>>session>>run)||session!=stageSession||run!=staged.run)
                return std::string("ERR stick session or run");
            if(op=="stick-open") {
                auto required=c;
                for(int j=1;j<16;j+=4)required.swingKp[j]=25.;
                if(!(args>>name)||args>>extra||!stickProfile(name)||!homeVerified||state!="WAIT"||
                   turn30Mismatch(required)||logDisabled||log.failed()||
                   prepared.valid()||incoming.valid()||!stickProfileName.empty()||staged.active||
                   manual.active||!focConfirmed||focReady!=16||!requestError.empty()||
                   !freeV3ConfigReady(c)||(name=="pair-v3"&&turn30Mismatch(c))||
                   !supportReadiness(target,feedback,servo,c).good(c))
                    return std::string("ERR stick needs verified stable HOME, feedback and matching configuration");
                stickRows.clear();sentIndex=0;stickProfileName=name;stickPose=pairv3::Home;stickClosing=false;stickBias={};
                staged.arm();homeVerified=false;state="STICK_IDLE";clearGate();gateStart=now;
                sourceSamples=0;completedSteps=0;stickToken.clear();stickKey='-';
                return std::string("OK stick armed; holding zero");
            }
            if(stickProfileName.empty()||!staged.active||stickClosing)return std::string("ERR inactive stick");
            if(op=="stick-close"&&!(args>>extra)){
                stickClosing=true;stickToken.clear();
                if(state!="STICK_MOVE"&&state!="STICK_SETTLE"){
                    staged.cancel();state="STICK_PARK";
                }
                return std::string("OK no further steps; pending swing will settle");
            }
            if(!(args>>gate>>nonce)||gate!=staged.gate||!stickTicket(nonce))
                return std::string("ERR stick boundary or ticket");
            if(op=="stick-load"&&(state=="STICK_IDLE"||state=="STICK_READY")&&!incoming.valid()){
                char key;
                if(!(args>>key)||args>>extra||(gate==0?key!='-':std::string("wsad").find(key)==std::string::npos))
                    return std::string("ERR stick key");
                try {
                    incoming=std::async(std::launch::async,readStickStep,std::cref(c),target.q,
                                        stickProfileName,gate,key,nonce,stickPose);
                    stickToken=nonce;stickKey=key;state="STICK_LOAD";
                    return std::string("OK checking only");
                }catch(const std::exception&){return std::string("ERR stick loader unavailable");}
            }
            if(op=="stick-drop"&&nonce==stickToken&&state=="STICK_READY"&&gate>0&&
               stickProfileName.rfind("v4-",0)==0&&!(args>>extra)){
                stickToken.clear();stickRows.clear();stickKey='-';state="STICK_IDLE";
                return std::string("OK unloaded");
            }
            if(op=="stick-go"&&nonce==stickToken&&state=="STICK_READY"){
                double issued=0;
                if(!(args>>issued)||args>>extra||!std::isfinite(issued)||issued>seconds()||seconds()-issued>.45)
                    return std::string("ERR expired stick intent");
                if(stickSpeedPending())return std::string("ERR stick stability pending");
                if(!stickReady())return std::string("ERR stick not ready or duplicate");
                index=sentIndex=0;state="STICK_MOVE";stickToken.clear();clearGate();
                std::cout<<"STICK run="<<run<<" gate="<<gate<<" key="<<stickKey<<std::endl;
                return std::string("OK single segment");
            }
            return std::string("ERR stick not ready or duplicate");
        }
        if(!stickProfileName.empty()&&text!="home")return std::string("ERR stick owns posture; close and home first");
        if(text=="home"){
            if(staged.active)return std::string("ERR staged run active; explicit hold cancels it before home");
            if(state=="ENABLE")return std::string("ERR soft-enable still confirming FOC; wait or stop");
            if(manual.anyReleased()||manual.anyRelocking())return std::string("ERR lock all released joints and wait for relock completion before home; no automatic relock or motion");
            if(startup) {
                const int j=R5StartupTurns::invalidHomeAxis(c,q,target.q,freshAxes);
                if(j>=0)return std::string("ERR ")+label(j,c.ids[j])+": home requires fresh feedback and target inside startup range";
            }
            requestError.clear();begin("RETURN_HOME",now);return std::string("OK returning to calibrated XML zero");
        }
        const bool releaseJoints=text.rfind("release ",0)==0,lockJoints=text.rfind("lock ",0)==0;
        if(releaseJoints||lockJoints) {
            try {
                if(homeReturn.active())throw std::runtime_error("finish home before manual release");
                if((!idle()&&state!="MANUAL_LOCKING")||prepared.valid())throw std::runtime_error("controller busy; wait or hold first");
                if(!focConfirmed||focReady!=16)throw std::runtime_error("all sixteen FOC states must be confirmed");
                if(!allSupport(target.load)||!allSupport(servo.load))
                    throw std::runtime_error("manual release needs all-leg support gains; home first");
                const auto selected=jointSelection(text.substr(releaseJoints?8:5),lockJoints);
                // Validate the complete request before changing any axis.
                if(releaseJoints) {
                    auto combined=manual.released;
                    for(int j=0;j<16;++j)combined[j]=combined[j]||selected[j];
                    if(std::all_of(combined.begin(),combined.end(),[](bool x){return x;}))
                        throw std::runtime_error("use stop/service-stop for all-axis release");
                    manual.release(selected,q,target);
                    for(int j=0;j<16;++j)if(selected[j])servo.resetAxis(j);
                } else {
                    for(int j=0;j<16;++j)if(selected[j]&&manual.released[j]&&std::abs(feedback[j].speedRadS)>2*deg)
                        throw std::runtime_error("stop moving each selected joint before locking (speed must be <=2 deg/s)");
                    const auto changed=manual.lock(selected,q,now,target);
                    for(int j=0;j<16;++j)if(changed[j])servo.resetAxis(j);
                }
                ++jointRequestId;requestError.clear();clearGate();
                if(manual.active)state=manual.state();
                target.dq={};target.tau={};target.load={{1,1,1,1}};
                stable=0;ratio=0;homeVerified=false;motionCompleted=false;
                std::cout<<"JOINT_"<<(releaseJoints?"RELEASE":"LOCK")<<" id="<<jointRequestId<<" selected="<<joined(selected)
                    <<" released="<<joined(manual.released)<<"; other targets and motor-side support PD retained\n"<<std::flush;
                return std::string("OK manual_id=")+std::to_string(jointRequestId)+(releaseJoints?"; selected joints receive zero torque; other support targets retained":"; capture current angles, restore selected gains over 1 second; other targets retained");
            } catch(const std::exception& e){return std::string("ERR ")+e.what();}
        }
        if(text=="joint"||text.rfind("joint ",0)==0)
            return std::string("ERR angle-driven diagnostics retired; use release JOINTS or lock JOINTS/all");
        const std::string turnPrefix="turn30-v2-next ";
        const bool turnNext=text.rfind(turnPrefix,0)==0;
        const bool bipedNext=text.rfind("biped-next ",0)==0;
        const bool freeNext=text.rfind("free-next ",0)==0;
        const std::string singleNext="stage-next-single-swing ";
        const bool singleSwingNext=text.rfind(singleNext,0)==0;
        if(turnNext||bipedNext||freeNext||singleSwingNext||text.rfind("stage-next ",0)==0) {
            if(!motorOnce.empty())return std::string("ERR motor-only task does not accept manual continuation");
            if(turnNext!=(staged.biped&&turn30(bipedTiming)))return std::string("ERR wrong turn30 stage profile");
            std::istringstream args(text.substr(turnNext?turnPrefix.size():singleSwingNext?singleNext.size():freeNext?10:11));
            if(turnNext){
                if(turnDeadline==0||seconds()>=turnDeadline)return std::string("ERR V2 permit unavailable or expired");
                if(!focConfirmed||focReady!=16)return std::string("ERR turn30 needs 16 fresh FOC replies");
                std::string direction,group;
                if(!(args>>direction>>group)||direction!=bipedTimingName(bipedTiming)||resumeIndex>=refs.size()||
                   group!=r5BipedGroupName(r5BipedGroup(resumeIndex,bipedTiming)))
                    return std::string("ERR wrong turn30 direction or group");
            }
            std::string session,run,gate,extra;args>>session>>run>>gate;
            if(args>>extra)return std::string("ERR malformed stage continuation");
            if(session!=stageSession||run!=std::to_string(staged.run)||gate!=std::to_string(staged.gate)||
               !staged.accept(staged.run,staged.gate,stageReady(),bipedNext||turnNext,freeNext,singleSwingNext))return std::string("ERR stale/duplicate/wrong-profile/not-ready stage continuation; current hold retained");
            clearGate();requestError.clear();state="CSV";index=resumeIndex;
            std::cout<<"R5_STAGE_NEXT run="<<staged.run<<" gate="<<staged.gate<<" next_source_index="<<index<<'\n'<<std::flush;
            return std::string("OK stage continuation accepted once; source samples resume in order");
        }
        const std::string motorPrefix="motor-once ";
        if(text.rfind(motorPrefix,0)==0){
            std::istringstream args(text.substr(motorPrefix.size()));
            std::string session,run,action,starts,path;
            args>>session>>run>>action>>starts;std::getline(args,path);
            if(!r5Backend||session!=stageSession||run!=std::to_string(staged.run)||
               state!="WAIT"||!homeVerified||!focConfirmed||focReady!=16||
               !requestError.empty()||!c.supportGate||c.j10Trial!=J10Trial::Off)
                return std::string("ERR motor-only requires current idle R5 session, HOME, gates and 16 FOC");
            if(action=="v3"||action=="v3-w"||action=="v3-s"){
                const bool multi=action!="v3";
                if((multi?(starts.size()!=2&&starts.size()!=4):(starts.size()!=1&&starts.size()!=3&&starts.size()!=6))||
                   (action=="v3-s"&&starts.front()!='3')||
                   starts.find_first_not_of("0123")!=std::string::npos||
                   starts.find_first_not_of(starts.front())!=std::string::npos)
                    return std::string("ERR expected one V3 command");
                return queueRunFile(trim(path),4*static_cast<int>(starts.size()),"R5_1",true,false,false,
                                    R5BipedTiming::Legacy,starts,Pid70Trial::Baseline,false,true,"v3",
                                    !multi?"":action=="v3-w"?"forward":"backward");
            }
            if(turn30Mismatch(c))return std::string("ERR expected V2 P002 settings");
            if(action=="forward"||action=="backward")
            {
                if(starts!="-"&&starts!="2"&&starts!="4")return std::string("ERR expected 1/2/4 translation cycles");
                return queueRunFile(trim(path),starts=="-"?1:starts[0]-'0',"R5_2-1",false,false,false,R5BipedTiming::Legacy,
                                    {},Pid70Trial::Baseline,false,false,action);
            }
            if(starts!="-")return std::string("ERR turns do not repeat");
            if(action!="left"&&action!="right")return std::string("ERR unknown motor-only direction");
            return queueRunFile(trim(path),1,"R5_2-1",true,true,false,
                                action=="left"?R5BipedTiming::Turn30Left:R5BipedTiming::Turn30Right,
                                {},Pid70Trial::Baseline,false,false,action);
        }
        const bool freeV3Start=text.rfind("free-v3-start ",0)==0;
        if(freeV3Start||text.rfind("free-start ",0)==0) {
            std::istringstream args(text.substr(freeV3Start?14:11));
            std::string starts,path;
            args>>starts;std::getline(args,path);
            if(starts.empty()||starts.size()>64||starts.find_first_not_of("0123")!=std::string::npos)
                return std::string("ERR free-start requires 1..64 explicit round starts");
            return queueRunFile(trim(path),4*static_cast<int>(starts.size()),"R5_1",true,false,false,R5BipedTiming::Legacy,starts,Pid70Trial::Baseline,false,freeV3Start);
        }
        const std::string singleStart="stage-start-single-swing ";
        if(text.rfind(singleStart,0)==0)
            return queueRunFile(trim(text.substr(singleStart.size())),4,"R5_1",true,false,false,
                                R5BipedTiming::Legacy,{},Pid70Trial::Baseline,true);
        const std::string turnStart="turn30-v2-start ";
        if(text.rfind(turnStart,0)==0){
            if(auto mismatch=turn30Mismatch(c))return std::string("ERR turn30 V2 P002 mismatch: ")+mismatch;
            if(!focConfirmed||focReady!=16)return std::string("ERR turn30 needs 16 fresh FOC replies");
            std::istringstream args(text.substr(turnStart.size()));
            std::string direction,path;args>>direction;std::getline(args,path);
            if(!r5Backend||(direction!="left"&&direction!="right")||c.j10Trial!=J10Trial::Off)
                return std::string("ERR turn30 requires R5, left/right and J10 trial off");
            return queueRunFile(trim(path),1,"R5_2-1",true,true,false,
                direction=="left"?R5BipedTiming::Turn30Left:R5BipedTiming::Turn30Right);
        }
        const bool g2Start=text.rfind("biped-start-g2 ",0)==0;
        if(g2Start||text.rfind("biped-start ",0)==0) {
            try {
                std::istringstream args(text.substr(g2Start?15:12));std::string count,path;args>>count;std::getline(args,path);
                const int cycles=stepCount(count);
                if(cycles!=2&&cycles!=4&&cycles!=8)return std::string("ERR biped cycles must be 2, 4 or 8");
                return queueRunFile(trim(path),cycles,"R5_2-1",true,true,false,g2Start?R5BipedTiming::G2:R5BipedTiming::Legacy);
            } catch(const std::exception& e){return std::string("ERR ")+e.what();}
        }
        const std::string leftRearStart="stage-start-left-rear ";
        if(text.rfind(leftRearStart,0)==0)
            return queueRunFile(trim(text.substr(leftRearStart.size())),1,"R5_1",true,false,true);
        const std::string pid70Start="stage-start-pid70 ";
        if(text.rfind(pid70Start,0)==0) {
            std::istringstream args(text.substr(pid70Start.size()));std::string mode,path;
            args>>mode;std::getline(args,path);
            Pid70Trial trial;
            if(mode=="j2_bias75")trial=Pid70Trial::J2Bias75;
            else if(mode=="j6_bias75")trial=Pid70Trial::J6Bias75;
            else if(mode=="front_bias75")trial=Pid70Trial::FrontBias75;
            else if(mode=="three_leg_bias")trial=Pid70Trial::ThreeLegBias;
            else if(mode=="three_leg_bias35")trial=Pid70Trial::ThreeLegBias35;
            else if(mode=="j6_kp28")trial=Pid70Trial::J6Kp28;
            else return std::string("ERR unknown PID70 trial");
            return queueRunFile(trim(path),4,"R5_1",true,false,false,R5BipedTiming::Legacy,{},trial);
        }
        if(text.rfind("stage-start ",0)==0) {
            try {
                std::istringstream args(text.substr(12));std::string count,path;args>>count;std::getline(args,path);
                return queueRunFile(trim(path),stepCount(count),"R5_1",true);
            } catch(const std::exception& e){return std::string("ERR ")+e.what();}
        }
        if(text.rfind("run-gait ",0)==0) {
            try {
                std::istringstream args(text.substr(9));std::string version,count,path;
                args>>version>>count;std::getline(args,path);path=trim(path);
                return queueRunFile(path,count=="0"?0:stepCount(count),version);
            } catch(const std::exception& e){return std::string("ERR ")+e.what();}
        }
        if(text.rfind("run-file ",0)==0) {
            try {
                std::istringstream args(text.substr(9));std::string count,path;
                args>>count;std::getline(args,path);path=trim(path);
                return queueRunFile(path,stepCount(count),activeVersion);
            } catch(const std::exception& e){return std::string("ERR ")+e.what();}
        }
        if(text=="run") {
            if(!motorOnce.empty()||staged.active||!stagePlan.after.empty())return std::string("ERR staged references cannot run automatically; use stage start/next");
            if(manual.homeRequired)return std::string("ERR lock released joints and finish home before starting a formal gait; current joint states retained");
            if(homeReturn.active())return std::string("ERR finish home before starting a gait; use home to resume or stop to release");
            if(refs.empty())return std::string("ERR no validated trajectory; export and restart controller");
            if(!idle())return std::string("ERR controller busy; hold first to interrupt");
            if(activePath!=defaultTrajectory(activeVersion))return queueRunFile(defaultTrajectory(activeVersion),0,activeVersion);
            requestError.clear();begin("BRIDGE",now);return std::string("OK ")+activeVersion+" trajectory accepted; 100Hz source samples with validated support gates";
        }
        return std::string("ERR use run/home/hold/status/stop, release JOINTS, or lock JOINTS/all");
    };
    auto summaryText=[&](const char* outcome) {
        std::ostringstream out;
        out<<"version="<<activeVersion<<"\nstartup_gait="<<c.version<<"\nshared_r4_backend=true\nchannels=4\naxes=16\ncontroller=motor_position_pd_with_bounded_support_integral\n"
              "contact_source=planned_trajectory\nonline_ik=false\ndynamics_compensation=false\n"
              "trajectory_timing=100hz_source_with_support_gates\nmotion_progress_scale=1_except_inserted_support_holds\nvelocity_scaling=hold_only\n"
           <<"support_control_revision="<<supportControlRevision<<"\nphase_arrival_wait="<<(c.supportGate?"true":"false")
           <<"\nbody_motion_observable=false\nsupport_gate_count="<<gateCount<<"\nsource_samples_sent="<<sourceSamples
           <<"\ngate_kind="<<gateKind<<"\ngate_reason="<<gateReason<<"\ngate_elapsed_s="<<gateElapsed<<"\ngate_stable_s="<<gateStable
           <<"\nintegral_deadband_deg="<<c.deadband/deg<<"\nintegral_limit_nm="<<c.integralLimit
           <<"\nintegral_slew_nm_s="<<c.integralSlew<<"\ntorque_budget_nm="<<joined(c.budget)<<'\n'
           <<"state="<<state<<"\noutcome="<<outcome<<"\nabort_reason="<<abortReason
           <<"\nrelease_requested="<<release<<"\nhome_verified="<<homeVerified<<"\nmotion_completed="<<motionCompleted
           <<"\nhome_angle_limits_disabled="<<homeReturn.active()
           <<"\njoint_angle_limits_enabled="<<(c.jointAngleLimits?"true":"false")
            <<"\ndiagnostic_torque_mode=false\ndiagnostic_controller=selected_zero_torque_release_other_axes_motor_pd"
            <<"\njoint_request_id="<<jointRequestId<<"\nmanual_diagnostic_active="<<manual.active
            <<"\nmanual_home_required="<<manual.homeRequired<<"\nreleased_joints="<<joined(manual.released)
            <<"\nruntime_fault_hold="<<fault.active<<"\nruntime_fault_policy_revision=1\ncritical_fault_global_stop=true"
            <<"\nfault_reason="<<fault.firstReason<<"\nfault_last_reason="<<fault.lastReason<<"\nfault_count="<<fault.count
            <<"\nchannel_available="<<joined(buses.available())<<"\nfeedback_fresh_channels="<<joined(freshChannels)
            <<"\nchannel_error_1="<<channelErrors[0]<<"\nchannel_error_2="<<channelErrors[1]<<"\nchannel_error_3="<<channelErrors[2]<<"\nchannel_error_4="<<channelErrors[3]
            <<"\nlog_disabled="<<(logDisabled||log.failed())
            <<"\nrelocking_joints="<<joined(manual.relocking)<<"\njoint_rigidity_scale="<<joined(rigidity)
            <<"\nrelease_origin_rad="<<joined(manual.origin)
           <<"\nfoc_confirmed="<<focConfirmed
           <<"\nconfig="<<c.path<<"\ntrajectory="<<activePath<<"\nrequested_steps="<<requestedSteps<<"\ncompleted_steps="<<completedSteps
           <<"\nrequest_error="<<requestError<<"\nmotor_ids="<<joined(c.ids)
           <<"\nlast_source_index="<<sentIndex<<"\nfeedback_model_rad="<<joined(q)<<"\nload_bias_nm="<<joined(servo.bias)<<'\n';
        out<<"stage_session="<<stageSession<<"\nstage_run="<<staged.run<<"\nstage_gate="<<staged.gate
           <<"\nstage_kind="<<stageGateName(staged.kind)<<"\nstage_cancelled="<<staged.cancelled<<'\n';
        if(!stickProfileName.empty())out<<"stick_profile="<<stickProfileName<<"\nstick_gate="<<staged.gate<<'\n';
        out<<"motor_once_action="<<motorOnce<<'\n';
        if(motorCycles){
            out<<"motor_cycles="<<motorCycles<<"\nmotor_cycles_completed="<<settledCycles<<'\n';
            for(int i=1;i<=settledCycles;++i)
                out<<"motor_cycle_"<<i<<"_first_index="<<cycleIndex[i-1]+1<<"\nmotor_cycle_"<<i<<"_last_index="<<cycleIndex[i]
                   <<"\nmotor_cycle_"<<i<<"_elapsed_s="<<cycleTime[i]-cycleTime[i-1]<<'\n';
        }
        out<<"stage_profile="<<(!stickProfileName.empty()?"r5_stick":!motorOnce.empty()?"r5_motor_once":!staged.mode?"none":staged.biped&&turn30(bipedTiming)?"r5_turn30_v2":staged.biped?"r5_biped":staged.singleSwing?"r5_single_swing":staged.freePlan?"r5_free":"r5_single_leg")
           <<"\nr5_single_swing_revision="<<(r5Backend?r5SingleSwingRevision:0)
           <<"\nfree_v3_active="<<(staged.freeV3?"true":"false")
           <<"\nsingle_swing_parameter_profile="<<(staged.singleSwing?"P003":"none")
           <<"\nbiped_stage_revision="<<r5BipedStageRevision
           <<"\ncompleted_groups="<<(staged.biped?r5BipedCompletedGroups(sentIndex,bipedTiming):0)<<'\n';
        if(staged.biped)out<<"biped_timing="<<bipedTimingName(bipedTiming)<<'\n';
        if(staged.biped&&turn30(bipedTiming))out<<"turn30_revision=2\nturn30_profile=P002\n"
            <<"turn30_max_permit_s="<<turn30PermitSeconds<<"\nturn30_gate_error_deg="<<c.gateError/deg<<'\n';
        out<<"cycle_timing="<<cycleTiming.json()<<'\n';
        out<<"cycle_totals="<<cycleTiming.totalsJson()<<'\n';
        out<<"scheduler_trial="<<scheduler.json()<<'\n';
        out<<"async_csv="<<log.json()<<'\n';
        if(c.j10Trial!=J10Trial::Off)out<<"r5_1_j10_trial="<<j10TrialName(c.j10Trial)<<'\n';
        if(staged.pid70Trial!=Pid70Trial::Baseline)out<<"stage_pid70_trial="<<pid70TrialName(staged.pid70Trial)<<'\n';
        if(startup)out<<"startup_encoder_turn="<<startup->json()<<'\n';
        if(staged.leftRear)out<<"stage_left_rear=true\n";
        return out.str();
    };
    auto finalSummary=[&](const char* outcome) {
        // Only called after buses.stop(), outside the live servo loop.
        log.finish();
        std::ofstream out(path+".session.txt");out<<summaryText(outcome);out.flush();
        const bool good=bool(out);out.close();
        if(!good||out.fail())std::cerr<<"session summary write failed: "<<path<<".session.txt\n";
    };
    try {
        while(running) {
          try {
            cycleTiming.prepareWait(seconds(),previous+.01,first);
            if(!first)std::this_thread::sleep_until(Clock::time_point(std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(previous+.01))));
            if(!running)break;
            const double now=seconds(),elapsed=now-start,rawDt=first?.01:now-previous;
            cycleTiming.begin(now,elapsed,rawDt);
            if(!first&&rawDt>.030)noteFault("control/communication gap exceeded existing 30ms deadline; no catch-up cycles",now);
            // No catch-up integration after a long scheduler/I/O gap.
            const double dt=rawDt>.030?.01:rawDt;
            previous=now;first=false;
            if(prepared.valid()&&prepared.wait_for(std::chrono::seconds(0))==std::future_status::ready) {
                try {
                    auto plan=prepared.get();
                    if(state=="PREPARE_RUN") {
                        refs=std::move(plan.refs);gatePlan=std::move(plan.support);stagePlan=std::move(plan.stages);activePath=std::move(plan.path);activeVersion=std::move(plan.version);requestedSteps=plan.steps;
                        sentIndex=0;
                        begin("BRIDGE",now);
                        std::cout<<"RUN_REQUEST gait="<<activeVersion<<" steps="<<requestedSteps<<" trajectory="<<activePath<<'\n'<<std::flush;
                    }
                } catch(const std::exception& e) {
                    if(state=="PREPARE_RUN") {
                        staged.cancel();requestError=e.what();state=priorHoldState;
                        std::cout<<"RUN_REQUEST rejected: "<<requestError<<"; support continues\n"<<std::flush;
                    }
                }
            }
            if(incoming.valid()&&incoming.wait_for(std::chrono::seconds(0))==std::future_status::ready){
                try {
                    auto step=incoming.get();
                    if(state=="STICK_LOAD"&&!stickClosing){
                        stickRows=std::move(step.rows);stickNext=step.next;sentIndex=0;
                        state="STICK_READY";
                    }
                }catch(const std::exception& e){
                    if(state=="STICK_LOAD"){requestError=e.what();state="STICK_BLOCKED";staged.cancel();}
                }
            }
            // Bound IPC work per cycle; a command flood must not starve motors.
            if(!ipcFailed) {
              try {
                for(int n=0;n<4;++n){auto request=server.receive();if(!request)break;server.reply(*request,commandLine(trim(request->text),now));}
              } catch(const SafetyFault&){throw;}
              catch(const std::exception& e){ipcFailed=true;noteFault(std::string("IPC unavailable: ")+e.what(),now);}
            }
            {
                pollfd p{STDIN_FILENO,POLLIN,0};
                if(::poll(&p,1,0)>0&&(p.revents&POLLIN)){char b[256];const auto n=::read(STDIN_FILENO,b,sizeof(b));if(n>0)input.append(b,n);}
                const auto pos=input.find('\n');if(pos!=input.npos){std::cout<<commandLine(trim(input.substr(0,pos)),now)<<'\n';input.erase(0,pos+1);}
            }
            if(!running)break;
            cycleTiming.mark(CycleTimingProbe::RequestsEnd,seconds());
            ratio=0;
            target.phase=state;
            if(fault.active)target=fault.frozen;
            else if(state=="RETURN_HOME"||state=="BRIDGE") {
                target.q=interpolate(from,goal,(now-phaseStart)/duration);
                if(now-phaseStart>=duration){state=state=="BRIDGE"?"VERIFY_START":"VERIFY_HOME";stable=0;target.q=goal;}
            } else if(state=="STICK_MOVE"){
                target=stickRows[index];sentIndex=index;ratio=1;
            } else if(state=="CSV") {
                target=refs[index];sentIndex=index;
                // Source q/dq/tau remain unchanged. Only added all-support
                // holds stretch wall time; no source samples are skipped.
                ratio=1;
            }
            rigidity=manual.update(q,now,target);
            if(manual.active&&!fault.active){state=manual.state();target.phase=state;}
            sourcePhase=(state=="CSV"||state=="SUPPORT_WAIT"||state=="SUPPORT_BLOCKED"||state=="STAGE_WAIT"||state=="STAGE_BLOCKED")&&!refs.empty()?refs[sentIndex].phase:target.phase;
            const double enable=fault.active?lastEnable:state=="ENABLE"?smooth((now-phaseStart)/c.enable):1;
            if(!fault.active)homeReturn.target(target.q,c,state);
            else homeReturn.faultHold(target.q,c,"fault-hold target");
            auto skipped=manual.released;const auto available=buses.available();
            for(int ch=0;ch<4;++ch)if(!available[ch])for(int slot=0;slot<4;++slot)skipped[4*ch+slot]=true;
            auto j10Phase=J10TrialPhase::Inactive;
            if(c.j10Trial!=J10Trial::Off&&staged.mode&&!staged.biped&&!staged.freePlan&&activeVersion=="R5_1") {
                j10Phase=fault.active ? J10TrialPhase::FaultHold : J10TrialPhase::SingleLeg;
                if(!fault.active&&state=="CSV"&&staged.active&&target.swing==j10Axis/4&&
                   target.load[j10Axis/4]<.999&&(target.phase=="lift"||target.phase=="travel"))
                    j10Phase=J10TrialPhase::Raising;
            }
            const bool pid70Raising=state=="CSV"&&staged.active&&
                (target.phase=="lift"||target.phase=="travel");
            const Pid70Control pid70{staged.pid70Trial,pid70Raising,fault.active||state=="CURRENT_HOLD"};
            Reference applied;
            auto learning=freshAxes;
            const bool stick=!stickProfileName.empty(),pairStick=stickProfileName=="pair-v3";
            if(stick){applied=target;stickBias.apply(applied,learning,servo,c,q,pairStick,
                staged.gate>0&&state!="STICK_MOVE"&&state!="STICK_SETTLE",fault.active,elapsed,dt);}
            const auto frames=servo.update(stick?applied:target,feedback,dt,elapsed,enable,skipped,rigidity,&learning,j10Phase,pid70,
                                           {staged.singleSwing||staged.freeV3||(stick&&!pairStick)});
            if(stick)stickBias.observe(servo);
            controlSample.capture(target,feedback,servo,c,freshAxes,elapsed,sentIndex,staged.run,staged.gate);
            lastValidated=target;lastEnable=enable;
            const Reference sentTarget=target;
            cycleTiming.mark(CycleTimingProbe::ControlEnd,seconds());
            // Also active during soft enable, homing, preparation and fault hold.
            if(motorStopLatched())throw SafetyFault("R5 motor software stop latched or unreadable");
            const auto observed=buses.exchangeLive(frames,feedback);
            cycleTiming.mark(CycleTimingProbe::ExchangeEnd,seconds());
            feedback=observed.feedback;freshChannels=observed.fresh;freshAxes=observed.freshAxes;
            if(observed.schedulerGap)noteFault("host scheduling gap during serial exchange; late feedback not treated as a device disconnect",seconds());
            for(int ch=0;ch<4;++ch) {
                if(observed.errors[ch]!=channelErrors[ch]) {
                    channelErrors[ch]=observed.errors[ch];
                    if(!channelErrors[ch].empty())noteFault(channelErrors[ch],now);
                }
            }
            // Like the validated biped entry, allow the initial STOP echo while
            // FOC engages. A pre-confirmation fault hold may retain the same
            // grace window, but it never extends the soft-enable boundary or
            // applies again after all FOC states have been confirmed.
            const bool allowStoppedTransition=!focConfirmed&&(state=="ENABLE"||fault.active)&&
                now-phaseStart<std::min(.25,c.enable);
            check(feedback,c,1,allowStoppedTransition,&freshAxes);
            if(startup)startup->observe(feedback,freshAxes,c);
            focReady=0;for(int j=0;j<16;++j)if(freshAxes[j]&&feedback[j].mode==1)++focReady;
            if(focReady==16){focConfirmed=true;buses.preserveOnUnexpectedExit();}
            q=modelPosition(feedback,c);
            if(!fault.active)homeReturn.feedback(q,c,state);
            else homeReturn.faultHold(q,c,"fault-hold feedback",&freshAxes);
            manualAppliedRequestId=jointRequestId;
            const double error=maxError(target.q,q);lastWork=(seconds()-now)*1000;lastDt=rawDt;
            cycleTiming.mark(CycleTimingProbe::FeedbackEnd,now+lastWork/1000.);
            if(state=="SUPPORT_WAIT"||state=="SUPPORT_BLOCKED"||state=="STAGE_WAIT"||state=="STAGE_BLOCKED") {
                gateElapsed=now-gateStart;readiness=supportReadiness(target,feedback,servo,c);
                if(state=="SUPPORT_WAIT"||state=="STAGE_WAIT") {
                    gateStable=readiness.good(c)?gateStable+dt:0;
                    gateReason=supportReason(readiness,c);
                }
            }
            if(stick&&(state=="STICK_SETTLE"||state=="STICK_IDLE"||state=="STICK_LOAD"||state=="STICK_READY")){
                gateElapsed=now-gateStart;readiness=supportReadiness(target,feedback,servo,c);
                if(!stickBias.restored())readiness.gainsReady=false;
                gateStable=readiness.good(c)?gateStable+dt:0;
                gateReason=supportReason(readiness,c);
                if(state!="STICK_READY"||gateStable>=c.gateDwell)stickSpeedReset=false;
                else if(!readiness.good(c))stickSpeedReset=(gateReason=="joint_speed");
            }
            // Log the command that was actually sent, before advancing state.
            cycleTiming.mark(CycleTimingProbe::CsvBegin,seconds());
            if(!logDisabled) {
                csvFrame.time=elapsed;csvFrame.rawDtMs=rawDt*1000;csvFrame.workMs=lastWork;
                csvFrame.sourceIndex=sentIndex;csvFrame.progressScale=ratio;
                csvFrame.gateElapsed=gateElapsed;csvFrame.gateStable=gateStable;csvFrame.gateCount=gateCount;
                csvFrame.controlDtMs=dt*1000;csvFrame.stageRun=staged.run;csvFrame.stageGate=staged.gate;
                csvFrame.supportGate=state=="SUPPORT_WAIT"||state=="SUPPORT_BLOCKED";
                csvFrame.diagnosticTorque=servo.diagnosticTorqueActive;csvFrame.manualActive=manual.active;csvFrame.faultHold=fault.active;
                bool textOk=csvFrame.state.assign(state);
                textOk&=csvFrame.phase.assign(sentTarget.phase);textOk&=csvFrame.gait.assign(activeVersion);
                textOk&=csvFrame.gateKind.assign(gateKind);textOk&=csvFrame.gateReason.assign(gateReason);
                textOk&=csvFrame.sourcePhase.assign(sourcePhase);textOk&=csvFrame.stageKind.assign(stageGateName(staged.kind));
                for(int j=0;j<16;++j) {
                    auto& a=csvFrame.axes[j];a.motorId=c.ids[j];a.q=q[j];a.qRef=sentTarget.q[j];
                    a.dq=c.sign[j]*feedback[j].speedRadS;a.dqRef=sentTarget.dq[j];a.kp=servo.kp[j];a.kd=servo.kd[j];
                    a.tauSource=sentTarget.tau[j];a.tauLoad=servo.bias[j];a.predicted=servo.predicted[j];
                    a.feedback=c.sign[j]*feedback[j].torqueNm;a.support=servo.load[j/4];
                    a.driverC=feedback[j].driverC;a.windingC=feedback[j].windingC;
                    a.error=(sentTarget.q[j]-q[j])/deg;a.velocityError=(sentTarget.dq[j]-c.sign[j]*feedback[j].speedRadS)/deg;
                    textOk&=a.integralState.assign(servo.integralState[j]?servo.integralState[j]:"");
                    a.integralDelta=servo.integralDelta[j];a.integralLimit=servo.integralLimit[j];a.budget=c.budget[j];a.headroom=servo.headroom[j];
                    a.feedbackHeadroom=c.budget[j]-std::abs(feedback[j].torqueNm);a.supportAge=servo.supportAge[j/4];
                    a.sourceDq=((state=="CSV"||state=="SUPPORT_WAIT"||state=="SUPPORT_BLOCKED"||state=="STAGE_WAIT"||state=="STAGE_BLOCKED")&&!refs.empty()?refs[sentIndex].dq[j]:sentTarget.dq[j]);
                    a.wireTau=servo.wireTorque[j];a.wireKp=servo.wireKp[j];a.wireKd=servo.wireKd[j];a.saturated=servo.saturated[j];
                    a.released=manual.released[j];a.relocking=manual.relocking[j];a.rigidity=rigidity[j];a.releaseOrigin=manual.origin[j];
                    a.channelAvailable=buses.available()[j/4];a.fresh=freshAxes[j];
                }
                if(textOk)log.submit(csvFrame);else log.rejectText();
            } else log.skippedCycle();
            cycleTiming.mark(CycleTimingProbe::CsvEnd,seconds());
            if(!logDisabled&&log.failed()) {
                logDisabled=true;noteFault(std::string("hardware log failed: ")+csvErrorName(log.error())+"; capture disabled",now);
            }
            if(fault.active&&!faultSummarySaved){log.requestSummary(summaryText("fault_hold"));faultSummarySaved=true;}
            if(state=="ENABLE"&&now-phaseStart>=c.enable) {
                // The strict mode check at this boundary has confirmed all 16
                // FOC replies before any return-home/trajectory interpolation.
                if(startup&&o.action!="hold") {
                    const int j=R5StartupTurns::invalidHomeAxis(c,q,target.q,freshAxes);
                    if(j>=0)throw SafetyFault(label(j,c.ids[j])+": invalid pose after soft enable; return blocked");
                }
                if(o.action=="hold"){state="CURRENT_HOLD";}
                else begin(o.action=="run"?"BRIDGE":"RETURN_HOME",now);
                std::cout<<"软使能完成：16轴FOC已确认，state="<<state<<'\n'<<std::flush;
            } else if(state=="VERIFY_HOME"||state=="VERIFY_START") {
                stable=error<=c.arrival?stable+dt:0;
                if(stable>=c.dwell) {
                    if(state=="VERIFY_HOME"){homeReturn.complete(q,c);state="WAIT";homeVerified=true;manual.homeComplete();}
                    else if(gatePlan.initial){sentIndex=0;startGate(0,now,"initial_support");}
                    else {state="CSV";index=0;}
                }
            } else if(state=="STICK_MOVE"){
                ++sourceSamples;
                if(index+1<stickRows.size())++index;
                else {
                    target.dq={};state="STICK_SETTLE";clearGate();gateStart=now;gateKind="stick_landing";++gateCount;
                }
            } else if(state=="STICK_SETTLE"){
                if(gateElapsed>=c.gateTimeout){
                    staged.cancel();state="STICK_BLOCKED";requestError="stick landing timeout; no resume";
                }else if(gateElapsed>=c.gateMin&&gateStable>=c.gateDwell&&readiness.good(c)&&focReady==16){
                    stickPose=stickNext;if(staged.gate)++completedSteps;
                    ++staged.gate;state=stickClosing?"STICK_PARK":"STICK_IDLE";
                    if(stickClosing)staged.cancel();
                }
            } else if(state=="CSV") {
                ++sourceSamples;
                if(staged.biped)completedSteps=r5BipedCompletedGroups(sentIndex,bipedTiming)/2;
                else if(singleLegGait(activeVersion)) {
                    if(target.phase=="touchdown"&&(index+1==refs.size()||refs[index+1].phase!="touchdown"||refs[index+1].swing!=target.swing))++completedSteps;
                } else completedSteps=std::min(requestedSteps,std::max(0,static_cast<int>(std::floor((target.t-3.+1e-7)/((activeVersion=="R4_2-1"||activeVersion=="R5_2")?8.:7.)))));
                if(staged.mode&&staged.active&&stagePlan.after[index]!=StageGate::None)enterStageGate(index+1,now,stagePlan.after[index]);
                else if(gatePlan.after[index])startGate(index+1,now,gatePlan.after[index]==1?"before_lift":"motion_end");
                else if(index+1<refs.size())++index;
                else {state="MOTION_HOLD";motionCompleted=true;target.dq={};target.tau={};target.load={{1,1,1,1}};}
            } else if(state=="STAGE_WAIT") {
                if(!motorOnce.empty()){
                    // No external NEXT, no retries. Stay on this exact sample until convergence.
                    const bool settled=gateElapsed>=c.gateMin&&gateStable>=c.gateDwell&&
                        readiness.good(c)&&focConfirmed&&focReady==16&&!fault.active&&
                        std::all_of(freshAxes.begin(),freshAxes.end(),[](bool x){return x;});
                    if(gateElapsed>=c.gateTimeout){
                        state="STAGE_BLOCKED";requestError="motor-only settling timeout; hold retained; no resume";
                    } else if(settled&&staged.kind==StageGate::Complete){
                        markCycle(now);
                        staged.active=false;stageSettled=true;state="STAGE_COMPLETE";motionCompleted=true;
                    } else if(settled&&staged.accept(staged.run,staged.gate,stageReady(),staged.biped,staged.freePlan)){
                        markCycle(now);
                        clearGate();state="CSV";index=resumeIndex;
                    }
                } else if((staged.biped||staged.freePlan||staged.singleSwing)&&staged.kind==StageGate::Complete&&gateElapsed>=c.gateMin&&
                   gateStable>=c.gateDwell&&readiness.good(c)&&
                   std::all_of(freshAxes.begin(),freshAxes.end(),[](bool x){return x;})) {
                    stageSettled=true;state="STAGE_COMPLETE";motionCompleted=true;
                } else if(turnDeadline>0&&now>=turnDeadline){
                    state="STAGE_BLOCKED";requestError="turn30 V2 permit expired; hold retained; no resume";
                    turnDeadline=0;
                } else if(stageReady()){
                    if(!stageSettled&&staged.biped&&turn30(bipedTiming))
                        turnDeadline=now+turn30PermitSeconds;
                    stageSettled=true;
                }
                else if(!stageSettled&&gateElapsed>=c.gateTimeout) {state="STAGE_BLOCKED";requestError="staged settling timeout: "+gateReason+"; hold retained; no automatic retry";}
            } else if(state=="SUPPORT_WAIT") {
                if(gateElapsed>=c.gateMin&&gateStable>=c.gateDwell) {
                    std::cout<<"SUPPORT_GATE ready kind="<<gateKind<<" wait_s="<<gateElapsed<<" error_deg="<<readiness.error/deg<<'\n'<<std::flush;
                    clearGate();
                    if(resumeIndex<refs.size()){state="CSV";index=resumeIndex;}
                    else {state="MOTION_HOLD";motionCompleted=true;target.dq={};target.tau={};target.load={{1,1,1,1}};}
                } else if(gateElapsed>=c.gateTimeout) {
                    state="SUPPORT_BLOCKED";
                    requestError="support settling timeout: "+gateReason+"; holding the boundary pose; use home/hold or stop";
                    std::cout<<"SUPPORT_GATE blocked reason="<<gateReason<<"; motion paused, support continues; no automatic retry\n"<<std::flush;
                }
            }
            cycleTiming.mark(CycleTimingProbe::ConsoleBegin,seconds());
            if(elapsed>=nextPrint){
                nextPrint=elapsed+.5;
                Joints actual=q,reference=target.q,torque{};
                for(int j=0;j<16;++j){actual[j]/=deg;reference[j]/=deg;torque[j]=c.sign[j]*feedback[j].torqueNm;}
                std::cout<<activeVersion<<" state="<<state<<" phase="<<target.phase<<" sample="<<sentIndex+1<<'/'<<refs.size()
                    <<" error="<<error/deg<<"deg work="<<lastWork<<"ms dt="<<dt*1000<<"ms progress_scale="<<ratio<<'\n'
                    <<"  FOC="<<focReady<<"/16 confirmed="<<focConfirmed<<'\n'
                    <<"  q_deg="<<joined(actual)<<"\n  target_deg="<<joined(reference)
                    <<"\n  torque_nm="<<joined(torque)<<"\n  load_nm="<<joined(servo.bias)<<'\n'<<std::flush;
            }
            cycleTiming.finish(seconds());
          } catch(const SafetyFault&){throw;}
            catch(const std::exception& e){noteFault(std::string("runtime exception: ")+e.what(),seconds());cycleTiming.finish(seconds(),false);previous=seconds();first=false;}
            catch(...){noteFault("unknown runtime exception",seconds());cycleTiming.finish(seconds(),false);previous=seconds();first=false;}
        }
        staged.cancel();buses.stop();finalSummary("released");
    } catch(const SafetyFault& e){abortReason=e.what();staged.cancel();buses.stop();finalSummary("aborted");std::cerr<<"critical motor safety fault; session="<<path<<".session.txt\n";throw;}
}
} // namespace
int main(int argc,char** argv) {
    std::signal(SIGINT,signalHandler);std::signal(SIGTERM,signalHandler);
    try {
        const auto o=options(argc,argv);
        if(o.action=="capabilities") {
            std::cout<<"{\"r5_startup_turn_guard_revision\":"<<(r5Backend?R5StartupTurns::revision:0)<<",\"r5_startup_guard_axes\":"<<(r5Backend?16:0)<<",\"motor_estop_revision\":"<<(r5Backend?1:0)<<",\"support_control_revision\":"<<supportControlRevision<<",\"runtime_fault_hold_supported\":true,\"runtime_fault_policy_revision\":1,\"cycle_timing_supported\":true,\"cycle_timing_revision\":"<<CycleTimingProbe::revision<<",\"scheduler_trial_supported\":true,\"scheduler_trial_revision\":"<<MainThreadScheduler::revision<<",\"async_csv_supported\":true,\"async_csv_revision\":"<<AsyncCsvLog::revision<<",\"critical_fault_global_stop\":true,\"bounded_support_integral\":true,\"support_gates\":true,\"unlimited_home_angles\":true,\"joint_diagnostic_supported\":false,\"joint_diagnostic_saturation\":false,\"joint_release_supported\":true,\"joint_release_revision\":1,\"configurable_joint_angle_limits\":true,\"antifold_c_supported\":"<<(r5Backend?"false":"true")<<",\"model_family\":"<<jsonString(r5Backend?"R5":"R4")<<",\"model_sha256\":\"" R4_MODEL_SHA "\",\"supported_gaits\":"<<supportedGaitsJson<<",\"body_motion_observable\":false,\"r5_single_leg_stages_supported\":"<<(r5Backend?"true":"false")<<",\"stage_control_revision\":"<<r5StageRevision<<",\"free_stage_revision\":"<<(r5Backend?r5FreeStageRevision:0)<<",\"free_v3_revision\":"<<(r5Backend?r5FreeV3Revision:0)<<",\"r5_biped_stages_supported\":"<<(r5Backend?"true":"false")<<",\"biped_stage_revision\":"<<r5BipedStageRevision
                     <<",\"stick_step_revision\":"<<(r5Backend?1:0)<<",\"motor_once_revision\":"<<(r5Backend?1:0)<<",\"turn30_revision\":"<<(r5Backend?2:0)
                     <<",\"stick_status_revision\":"<<(r5Backend?1:0)
                     <<",\"motor_cycles_revision\":"<<(r5Backend?1:0)
                     <<",\"r5_pid70_trial_revision\":"<<(r5Backend?r5Pid70TrialRevision:0)
                     <<",\"r5_single_swing_revision\":"<<(r5Backend?r5SingleSwingRevision:0)<<"}\n";return 0;
        }
        if(o.action=="help"||o.action=="--help") {std::cout<<"" R4_RELEASE_NAME " hardware: preview/check/zero/home/hold/run/stop [--config PATH] [--socket PATH] [--duration S]\n"
            <<"Stationary home/WAIT comparison only: --scheduler-trial-priority 1..20 (default 0, unchanged scheduling).\n"
            <<"Read-only single-swing-check --config PATH --gait R5_1 --steps 4 --trajectory PATH; no serial access.\n";return 0;}
        const bool stopping=o.action=="stop";
        auto c=loadConfig(o.config,stopping);
        if(!stopping&&!o.gait.empty()) {
            if(!gaitVersion(c.version))throw std::runtime_error("unknown configuration gait version");
            if(c.version!=o.gait)c.trajectory="trajectories/"+o.gait+"/gait.csv";
            c.version=o.gait; // Gait selection never changes hardware calibration or control gains.
        }
        const std::string expected=o.gait.empty()?R4_RELEASE_NAME:o.gait;
        const auto selectedTrajectory=o.trajectory.empty()?c.trajectory:o.trajectory;
        if(stopping){Buses buses(c.ports,c.ids,true);buses.stop();const bool confirmed=buses.confirmStopped();
            std::cout<<(confirmed?"All sixteen STOP states confirmed.\n":"STOP sent to every available channel; confirmation incomplete.\n");return confirmed?0:2;}
        if(o.action=="validate"){validate(c,true,expected);printRouting(c);std::cout<<"Live configuration valid; no serial opened.\n";return 0;}
        if(o.action=="motor-check-forward"||o.action=="motor-check-backward"){
            if(!r5Backend||o.gait!="R5_2-1"||o.trajectory.empty())
                throw std::runtime_error("expected explicit R5_2-1 translation");
            validate(c,true,"R5_2-1");
            const auto refs=trajectory(o.trajectory,c,"R5_2-1");
            r5TranslationPlan(refs,supportPlan(refs,c,"R5_2-1"),o.action.substr(12),c,o.motorCycles);
            std::cout<<o.action<<" OK rows="<<refs.size()<<" no serial access\n";
            return 0;
        }
        if(o.action=="turn30-v2-check-left"||o.action=="turn30-v2-check-right"){
            if(!r5Backend||o.gait!="R5_2-1"||o.trajectory.empty())
                throw std::runtime_error("turn30 check requires R5_2-1 and an explicit trajectory");
            validate(c,true,"R5_2-1");
            const auto timing=o.action=="turn30-v2-check-left"?R5BipedTiming::Turn30Left:R5BipedTiming::Turn30Right;
            const auto refs=trajectory(o.trajectory,c,"R5_2-1");
            const auto plan=supportPlan(refs,c,"R5_2-1");
            const auto gates=r5BipedStagePlan(refs,c,1,timing);
            if(plan.initial||plan.after[299]!=1||plan.after[649]!=1||plan.after[999]!=2||
               gates.after[299]!=StageGate::BipedReady||gates.after[649]!=StageGate::BipedLanded||
               gates.after[999]!=StageGate::Complete)throw std::runtime_error("turn30 boundary mismatch");
            std::cout<<bipedTimingName(timing)<<" V2 P002 OK rows=1000 gates=299,649,999"
                     <<" joint_limits="<<(c.jointAngleLimits?"enabled":"disabled")<<" no serial access\n";
            return 0;
        }
        if(o.action=="single-swing-check") {
            if(!r5Backend||o.gait!="R5_1"||o.steps!=4||o.trajectory.empty())
                throw std::runtime_error("single-swing-check requires R5_1, four swings and an explicit trajectory");
            validate(c,false,"R5_1");
            if(!singleSwingConfigReady(c))
                throw std::runtime_error("single-swing-check requires compatible P002/P003 configuration");
            const auto refs=trajectory(o.trajectory,c,"R5_1");
            const int count=trajectorySteps(refs,"R5_1");
            if(count!=o.steps)throw std::runtime_error("single-swing-check reference step count mismatch");
            supportPlan(refs,c,"R5_1");
            const auto stages=r5StagePlan(refs,c,count,false,{},true);
            std::cout<<"{\"model_family\":\"R5\",\"model_sha256\":\"" R4_MODEL_SHA
                     "\",\"profile\":\"r5_single_swing\",\"parameter_profile\":\"P003\",\"steps\":4,\"r5_single_swing_revision\":"
                     <<r5SingleSwingRevision<<",\"rows\":"<<refs.size()<<",\"boundaries\":[";
            bool first=true;
            for(std::size_t i=0;i<stages.after.size();++i)if(stages.after[i]!=StageGate::None) {
                if(!first)std::cout<<',';
                std::cout<<i;first=false;
            }
            std::cout<<"]}\n";
            return 0;
        }
        if(o.action=="free-check"||o.action=="free-v3-check") {
            if(!r5Backend||o.gait!="R5_1"||o.trajectory.empty()||o.roundStarts.empty())
                throw std::runtime_error("free-check requires R5_1, an explicit trajectory and round starts");
            validate(c,false,"R5_1");
            const auto refs=trajectory(o.trajectory,c,"R5_1");
            const int count=trajectorySteps(refs,"R5_1");
            supportPlan(refs,c,"R5_1");
            const auto stages=r5StagePlan(refs,c,count,false,o.roundStarts,false,o.action=="free-v3-check",o.motorDirection);
            std::cout<<"{\"rows\":"<<refs.size()<<",\"boundaries\":[";
            bool first=true;
            for(std::size_t i=0;i<stages.after.size();++i)if(stages.after[i]!=StageGate::None) {
                if(!first)std::cout<<',';
                std::cout<<i;first=false;
            }
            std::cout<<"]}\n";
            return 0;
        }
        const bool motion=o.action=="home"||o.action=="hold"||o.action=="run";
        if(!motion&&o.action!="preview"&&o.action!="check"&&o.action!="zero")throw std::runtime_error("unknown hardware action");
        if(motion&&motorStopLatched())throw std::runtime_error("R5 motor software stop latched or unreadable; no enable");
        validate(c,motion,expected);printRouting(c);
        std::vector<Reference> refs;
        if(o.action=="preview"||motion) {
            try{refs=trajectory(selectedTrajectory,c);if(hasStageMarkers(refs))throw std::runtime_error("staged references require the explicit stage-start protocol");const auto plan=supportPlan(refs,c,c.version);std::cout<<"轨迹="<<selectedTrajectory<<" samples="<<refs.size()<<" source_duration="<<refs.back().t<<"s support_gates="<<std::count_if(plan.after.begin(),plan.after.end(),[](unsigned char x){return x!=0;})<<"；实际时长另含稳定等待\n";}
            catch(const std::exception& e){if(o.action=="run"||(o.action=="preview"&&c.version=="R4_2-1"))throw;refs.clear();std::cout<<"轨迹尚不可用："<<e.what()<<'\n';}
        }
        if(o.steps&&trajectorySteps(refs,c.version)!=o.steps)throw std::runtime_error("trajectory step count does not match request; use sim.sh VERSION hw run --steps N to prepare it");
        if(o.action=="preview"){std::cout<<"只读预检；未打开串口。实机使能前必须完成四路端口、16轴方向/零位/机械限位确认。\n";return 0;}
        if(o.action=="zero")std::cout<<"零位采集：须已人工摆为当前R4 XML的16轴q=0姿态；不会由模型自动推断编码器零位。\n";
        MainThreadScheduler scheduler(o.schedulerPriority);
        if(scheduler.enabled())std::cout<<"SCHEDULER_TRIAL "<<scheduler.json()<<"\n仅回零/WAIT对照；摆腿和手动关节动作已禁用。\n"<<std::flush;
        countdown(o.countdown);Buses buses(c.ports,c.ids);
        if(o.action=="check"||o.action=="zero")stoppedCheck(buses,c,o.action=="zero");
        else session(buses,c,o,refs,scheduler);
        return 0;
    } catch(const SafetyFault& e){std::cerr<<"严重电机保护终止："<<e.what()<<"\n已向可用串口尝试全机STOP。\n";return 1;}
      catch(const std::exception& e){std::cerr<<"命令终止："<<e.what()<<"\n请查看状态及日志；显式卸力使用stop/service-stop。\n";return 1;}
}
