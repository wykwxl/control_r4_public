// 功能与用途：自动化回归：检查R5单足的分段轨迹合法性、一次性继续令牌和停稳门，用于板端或隔离测试环境中的功能验证。
// Pure plan/protocol contract; no serial object, simulator or systemd.
#include "r5_stages.hpp"
#include "startup_j6.hpp"
#include "r5_motor_stop.hpp"
#include <iostream>
#include <utility>
using namespace r4;
namespace {
void require(bool value,const char* message){if(!value)throw std::runtime_error(message);}
template<class F>void rejects(F action){bool failed=false;try{action();}catch(const std::runtime_error&){failed=true;}require(failed,"invalid stage plan accepted");}
std::vector<Reference> fixture(int steps,bool leftRear=false,bool free=false) {
    std::vector<Reference> refs;
    auto add=[&](const char* phase,int leg,bool swing=false) {
        for(int n=0;n<4;++n){Reference r;r.t=refs.size()*.01;r.phase=phase;r.swing=leg;if(swing)r.load[leg]=0;refs.push_back(r);}
    };
    add("startup",-1);add("settle",-1);add(free?"R5_STAGE_FREE_READY":"R5_STAGE_READY",-1);
    const int order[]={0,3,1,2};
    const int freeOrder[]={1,2,0,3,3,1,2,0};
    for(int n=0;n<steps;++n) {
        const int leg=free?freeOrder[n]:leftRear?r5StageLeftRearLeg:order[n%4];
        if(!free){add("body_shift",-1);add("body_settle",-1);add("R5_STAGE_BEFORE_LIFT",leg);}
        for(const char* phase:{"lift","travel","lower","touchdown"})add(phase,leg,true);
        add("R5_STAGE_LANDING_SETTLE",leg);add(free?"R5_STAGE_FREE_LANDED":"R5_STAGE_LANDED",leg);
    }
    add("done",-1);return refs;
}
void plans() {
    Config c;
    for(int count:{1,4,8}) {
        const auto refs=fixture(count);const auto plan=r5StagePlan(refs,c,count);
        int gates=0;for(auto g:plan.after)gates+=g!=StageGate::None;
        require(gates==2*count+1,"incorrect stage boundary count");
        require(plan.after.back()==StageGate::Complete,"last hold did not complete finite run");
    }
    auto refs=fixture(1);refs[11].dq[0]=.01;rejects([&]{r5StagePlan(refs,c,1);});
    refs=fixture(1);refs[12].q[0]=.01;rejects([&]{r5StagePlan(refs,c,1);});
    refs=fixture(1);refs[12].load[0]=0;rejects([&]{r5StagePlan(refs,c,1);});
    refs=fixture(1);refs[24].swing=3;rejects([&]{r5StagePlan(refs,c,1);});
    refs=fixture(1);refs[0].tau[0]=1;rejects([&]{r5StagePlan(refs,c,1);});
    refs=fixture(1);rejects([&]{r5StagePlan(refs,c,2);});
    const auto rear=fixture(1,true);
    require(r5StagePlan(rear,c,1,true).after.back()==StageGate::Complete,"left-rear trial has no completion gate");
    rejects([&]{r5StagePlan(rear,c,1);});
    rejects([&]{r5StagePlan(refs,c,1,true);});
    rejects([&]{r5StagePlan(fixture(4),c,4,true);});
    c.supportGate=false;rejects([&]{r5StagePlan(refs,c,1);});
}
void freePlans() {
    Config c;
    auto refs=fixture(8,false,true);
    const auto plan=r5StagePlan(refs,c,8,false,"13");
    require(plan.after[11]==StageGate::FreeReady&&plan.after[35]==StageGate::FreeLanded&&
            plan.after.back()==StageGate::Complete,"free boundaries are not tied to completed swings");
    int gates=0;for(auto g:plan.after)gates+=g!=StageGate::None;
    require(gates==9,"free reference must expose position plus eight swing boundaries");
    rejects([&]{r5StagePlan(refs,c,8);});
    rejects([&]{r5StagePlan(refs,c,8,false,"10");});
    rejects([&]{r5StagePlan(refs,c,8,false,"1");});
    rejects([&]{r5StagePlan(fixture(8),c,8,false,"13");});
    refs[12].load[2]=0;
    rejects([&]{r5StagePlan(refs,c,8,false,"13");});
}
Config singleSwingConfig(double liftKp=25.) {
    Config c;c.ids=defaultIds;c.sign.fill(1);c.budget.fill(20);
    c.stanceKp.fill(60);c.stanceKd.fill(1.2);c.swingKp.fill(20);c.swingKd.fill(.4);
    for(int j:{1,5,9,13})c.swingKp[j]=liftKp;
    return c;
}
void freeV3Plans() {
    auto c=singleSwingConfig();
    auto multi=fixture(8,false,true);
    for(auto& r:multi) {
        if(r.phase=="R5_STAGE_FREE_READY")r.phase="R5_STAGE_V3_W_READY";
        if(r.phase=="R5_STAGE_FREE_LANDED")r.phase="R5_STAGE_V3_LANDED";
    }
    rejects([&]{r5StagePlan(multi,c,8,false,"13",false,true,"forward");});
    // Replace the second leg order with the same start as the first round.
    std::copy_n(multi.begin()+12,96,multi.begin()+108);
    for(std::size_t i=108;i<204;++i)multi[i].t=i*.01;
    const auto repeated=r5StagePlan(multi,c,8,false,"11",false,true,"forward");
    require(repeated.after[107]==StageGate::FreeLanded&&repeated.after.back()==StageGate::Complete,
            "missing cycle boundary or end");
    rejects([&]{r5StagePlan(multi,c,8,false,"11",false,true);});
    rejects([&]{r5StagePlan(multi,c,8,false,"11",false,true,"backward");});
    rejects([&]{r5StagePlan(multi,c,8,false,"11",false,true,"left");});
    rejects([&]{r5StagePlan(multi,c,8,false,"11",false,false,"forward");});
    auto refs=fixture(4,false,true);
    rejects([&]{r5StagePlan(refs,c,4,false,"1",false,true);});
    refs[13].dq[0]=88*deg;
    rejects([&]{r5StagePlan(refs,c,4,false,"1");});
    for(auto& r:refs) {
        if(r.phase=="R5_STAGE_FREE_READY")r.phase="R5_STAGE_V3_READY";
        if(r.phase=="R5_STAGE_FREE_LANDED")r.phase="R5_STAGE_V3_LANDED";
    }
    auto pulse=[&](double speed) {
        refs[13].dq[0]=speed*deg;refs[13].q[0]=speed*deg*.01;
        refs[14].dq[0]=-speed*deg;
    };
    for(double speed:{80.,88.,90.}) {
        pulse(speed);
        const auto plan=r5StagePlan(refs,c,4,false,"1",false,true);
        require(plan.after[11]==StageGate::FreeReady&&plan.after.back()==StageGate::Complete,
                "missing V3 boundaries");
        rejects([&]{r5StagePlan(refs,c,4,false,"1");});
    }
    pulse(90.1);rejects([&]{r5StagePlan(refs,c,4,false,"1",false,true);});
    pulse(88.);refs[13].q[0]=0.;
    rejects([&]{r5StagePlan(refs,c,4,false,"1",false,true);});
    pulse(88.);c.swingKp[5]=28.;
    rejects([&]{r5StagePlan(refs,c,4,false,"1",false,true);});
    R5StageRun run;
    rejects([&]{run.arm(false,false,false,Pid70Trial::Baseline,false,true);});
    run.arm(false,false,true,Pid70Trial::Baseline,false,true);
    run.cancel();require(run.freeV3,"V3 hold lost task gains");
    run.clear();require(!run.freeV3,"V3 override leaked after reset");
}
std::vector<Reference> singleSwingFixture() {
    auto refs=fixture(4);
    refs.erase(std::remove_if(refs.begin(),refs.end(),[](const Reference& r) {
        return r.phase=="body_shift"||r.phase=="body_settle"||r.phase=="R5_STAGE_BEFORE_LIFT";
    }),refs.end());
    for(std::size_t i=0;i<refs.size();++i) {
        auto& r=refs[i];r.t=i*.01;
        if(r.phase=="travel")r.q[4*r.swing+1]=(r.swing==0||r.swing==2?1.:-1.)*69.5*deg;
    }
    return refs;
}
void singleSwingPlansAndConfiguration() {
    const auto c=singleSwingConfig();
    require(singleSwingConfigReady(c)&&singleSwingConfigReady(singleSwingConfig(30.)),
            "single-swing rejected a complete P002/P003 parameter group");
    for(int j=0;j<16;++j) {
        auto wrong=c;wrong.budget[j]=19.;require(!singleSwingConfigReady(wrong),"single-swing accepted an unknown torque budget");
        wrong=c;wrong.stanceKp[j]=61.;require(!singleSwingConfigReady(wrong),"single-swing accepted unknown support gains");
        wrong=c;wrong.stanceKd[j]=1.1;require(!singleSwingConfigReady(wrong),"single-swing accepted unknown support damping");
        wrong=c;wrong.swingKd[j]=.5;require(!singleSwingConfigReady(wrong),"single-swing accepted unknown swing damping");
        wrong=c;wrong.swingKp[j]+=5.;require(!singleSwingConfigReady(wrong),"single-swing accepted mixed or unknown swing gains");
    }
    auto wrong=c;wrong.j10Trial=J10Trial::Bias75;
    require(!singleSwingConfigReady(wrong),"single-swing combined with the J10 bias trial");
    wrong=c;wrong.rate=99.;require(!singleSwingConfigReady(wrong),"single-swing accepted a different sample rate");
    wrong=c;wrong.supportGate=false;require(!singleSwingConfigReady(wrong),"single-swing accepted disabled support gates");
    auto refs=singleSwingFixture();
    const auto plan=r5StagePlan(refs,c,4,false,{},true);
    std::vector<std::size_t> gates;
    for(std::size_t i=0;i<plan.after.size();++i)if(plan.after[i]!=StageGate::None)gates.push_back(i);
    require(gates==std::vector<std::size_t>({11,35,59,83,111}),"single-swing did not expose five exact source boundaries");
    require(plan.after[11]==StageGate::SingleSwingReady&&plan.after[35]==StageGate::SingleSwingLanded&&
            plan.after.back()==StageGate::Complete,"single-swing did not preserve its own gate identity");
    rejects([&]{r5StagePlan(refs,c,4);});
    rejects([&]{r5StagePlan(refs,c,4,false,"0");});
    rejects([&]{r5StagePlan(refs,c,4,false,"0",true);});
    rejects([&]{r5StagePlan(fixture(4),c,4,false,{},true);});
    rejects([&]{r5StagePlan(refs,c,3,false,{},true);});
    for(int leg=0;leg<4;++leg) {
        auto invalid=refs;
        for(auto& r:invalid)if(r.phase=="travel"&&r.swing==leg)r.q[4*leg+1]*=-1.;
        rejects([&]{r5StagePlan(invalid,c,4,false,{},true);});
    }
    auto invalid=refs;invalid[11].dq[0]=.01;rejects([&]{r5StagePlan(invalid,c,4,false,{},true);});
    invalid=refs;invalid[12].q[0]=.01;rejects([&]{r5StagePlan(invalid,c,4,false,{},true);});
    invalid=refs;invalid[12].load[1]=0.;rejects([&]{r5StagePlan(invalid,c,4,false,{},true);});
    invalid=refs;invalid[0].tau[0]=1.;rejects([&]{r5StagePlan(invalid,c,4,false,{},true);});
    invalid=refs;invalid[16].dq[0]=81.*deg;rejects([&]{r5StagePlan(invalid,c,4,false,{},true);});
}
void singleSwingP003OverrideAndHold() {
    const auto c=singleSwingConfig(),p003=singleSwingConfig(30.);
    for(int leg=0;leg<4;++leg) {
        Servo task(c),expected(p003),baseline(c);Reference ref;Replies feedback{};double time=0.;
        ref.q.fill(.02);
        const auto tick=[&](bool active,bool hold=false) {
            time+=.01;
            const auto frames=task.update(ref,feedback,.01,time,1.,{},fullRigidity(),nullptr,
                                          J10TrialPhase::Inactive,{Pid70Trial::Baseline,false,hold},{active});
            const auto wanted=expected.update(ref,feedback,.01,time,1.);
            const auto original=baseline.update(ref,feedback,.01,time,1.);
            for(int axis=0;axis<16;++axis)
                require(frames[axis]==(active?wanted[axis]:original[axis]),"single-swing task gains differed from P003 or leaked while inactive");
            require(task.j2LiftBiasDelta()==0.&&task.j6LiftBiasDelta()==0.&&task.j14LiftBiasDelta()==0.,
                    "single-swing unexpectedly applied a PID70 bias adjustment");
        };
        for(int n=0;n<200;++n)tick(true);
        ref.swing=leg;ref.load[leg]=0.;ref.q[4*leg+1]=.2;ref.dq[4*leg+1]=.1;
        for(int n=0;n<100;++n)tick(true);
        require(task.wireKp[4*leg+1]==30.&&task.wireKd[4*leg+1]==.4,"single-swing omitted a lift joint P003 gain");
        for(int joint=0;joint<4;++joint)if(joint!=1)
            require(task.wireKp[4*leg+joint]==20.&&task.wireKd[4*leg+joint]==.4,"single-swing changed a non-lift swing joint");
        ref.dq={};for(int n=0;n<20;++n)tick(true,true);
        require(task.wireKp[4*leg+1]==30.,"single-swing hold reverted its task gains");
        require(c.swingKp[4*leg+1]==25.&&singleSwingConfigReady(c),"single-swing modified the persistent parameter fixture");
        rejects([&]{task.update(ref,feedback,.01,time,1.,{},fullRigidity(),nullptr,
                               J10TrialPhase::Inactive,{Pid70Trial::ThreeLegBias35,true,false},{true});});
        Servo inactive(c),legacy(c);
        for(int n=0;n<100;++n) {
            time+=.01;
            require(inactive.update(ref,feedback,.01,time,1.,{},fullRigidity(),nullptr,{}, {}, {false})==
                    legacy.update(ref,feedback,.01,time,1.),"cleared single-swing mode changed the legacy P002 path");
        }
    }
}
void protocol() {
    R5StageRun run;run.arm();const auto first=run.run;run.enter(StageGate::Ready);
    require(!run.accept(first,run.gate,false),"unready stage continued");
    require(!run.accept(first+1,run.gate,true),"wrong run continued");
    require(!run.accept(first,run.gate+1,true),"wrong gate continued");
    const auto gate=run.gate;
    require(run.accept(first,gate,true),"ready gate did not continue");
    require(!run.accept(first,gate,true),"duplicate continuation accepted");
    run.enter(StageGate::BeforeLift);require(!run.accept(first,gate,true),"old gate unlocked new stage");
    run.cancel();require(!run.accept(first,run.gate,true),"cancelled run continued");
    run.clear();run.arm();run.enter(StageGate::Ready);
    require(run.run!=first&&!run.accept(first,run.gate,true),"new run reused old permit");
    run.enter(StageGate::Complete);require(!run.active&&!run.waiting&&!run.accept(run.run,run.gate,true),"completed run advanced");
    run.arm(false,true);require(run.leftRear&&!run.biped,"left-rear trial did not preserve its stage identity");
    run.arm();require(!run.leftRear,"normal stage inherited left-rear trial mode");
    run.arm(false,false,false,Pid70Trial::J6Bias75);run.cancel();
    require(run.pid70Trial==Pid70Trial::J6Bias75,"fault hold lost the bias trial identity");
    run.arm();require(run.pid70Trial==Pid70Trial::Baseline,"normal stage inherited a J6 trial");
    run.arm(false,false,true);run.enter(StageGate::FreeReady);
    require(!run.accept(run.run,run.gate,true)&&!run.accept(run.run,run.gate,true,true),
            "legacy token unlocked a free swing");
    require(run.accept(run.run,run.gate,true,false,true),"free token did not advance its ready gate");
    require(!run.accept(run.run,run.gate,true,false,true),"duplicate free token advanced twice");
    run.clear();run.arm();run.enter(StageGate::Ready);
    require(!run.accept(run.run,run.gate,true,false,true),"free token unlocked a legacy swing");
    run.clear();run.arm(false,false,false,Pid70Trial::Baseline,true);run.enter(StageGate::SingleSwingReady);
    require(!run.accept(run.run,run.gate,true)&&!run.accept(run.run,run.gate,true,true)&&
            !run.accept(run.run,run.gate,true,false,true),"another profile token unlocked single-swing");
    require(!run.accept(run.run+1,run.gate,true,false,false,true)&&
            !run.accept(run.run,run.gate+1,true,false,false,true)&&
            !run.accept(run.run,run.gate,false,false,false,true),"single-swing accepted stale or unready continuation");
    require(run.accept(run.run,run.gate,true,false,false,true)&&
            !run.accept(run.run,run.gate,true,false,false,true),"single-swing continuation was not exactly once");
    run.enter(StageGate::SingleSwingLanded);run.cancel();
    require(run.singleSwing&&!run.active&&!run.accept(run.run,run.gate,true,false,false,true),
            "single-swing cancellation lost hold identity or resumed motion");
    run.clear();require(!run.singleSwing,"explicit clear retained P003 task identity");
    run.arm();run.enter(StageGate::Ready);
    require(!run.accept(run.run,run.gate,true,false,false,true),"single-swing token unlocked a legacy stage");
    rejects([&]{run.arm(false,false,true,Pid70Trial::Baseline,true);});
    rejects([&]{run.arm(true,false,false,Pid70Trial::Baseline,true);});
    rejects([&]{run.arm(false,false,false,Pid70Trial::ThreeLegBias35,true);});
}

void j10TrialsKeepOtherAxesAndSupportMemory() {
    Config base;
    base.ids=defaultIds;base.sign.fill(1);base.budget.fill(20);
    base.stanceKp.fill(60);base.stanceKd.fill(1.2);base.swingKp.fill(25);base.swingKd.fill(.4);
    auto kp=base;kp.j10Trial=J10Trial::Kp30;
    auto bias=base;bias.j10Trial=J10Trial::Bias75;
    Servo normal(base),stronger(kp),relieved(bias);
    Reference ref;Replies feedback{};double time=0.;
    ref.q[j10Axis]=-.05;
    auto cycle=[&](J10TrialPhase phase) {
        time+=.01;
        const auto expected=normal.update(ref,feedback,.01,time,1.);
        for(auto* servo:{&stronger,&relieved}) {
            const auto actual=servo->update(ref,feedback,.01,time,1.,{},fullRigidity(),nullptr,phase);
            for(int j=0;j<16;++j)if(j!=j10Axis||phase==J10TrialPhase::Inactive)
                require(actual[j]==expected[j],"J10 trial changed a non-target motor frame");
        }
    };
    // The fixture learns about 1.45 Nm/s after the 0.15 s settling delay.
    for(int n=0;n<500;++n)cycle(J10TrialPhase::Inactive);
    const auto learned=normal.bias[j10Axis];
    require(std::abs(learned+6.)<1e-9,"negative support bias fixture not established");

    ref.load[j10Axis/4]=0;ref.q[j10Axis]=.2;
    for(int n=0;n<100;++n)cycle(J10TrialPhase::Inactive);
    require(stronger.wireKp[j10Axis]==25&&relieved.bias[j10Axis]==learned,"trial leaked into another profile");
    for(int n=0;n<100;++n) {
        const auto before=relieved.bias[j10Axis];
        cycle(J10TrialPhase::Raising);
        require(std::abs(relieved.bias[j10Axis]-before)<=base.integralSlew*.01+1e-10,"bias entry slew exceeded");
    }
    require(stronger.wireKp[j10Axis]==30&&stronger.bias[j10Axis]==learned,"Kp-only trial changed bias");
    const auto reduced=relieved.bias[j10Axis];
    require(relieved.wireKp[j10Axis]==25&&std::abs(reduced-.75*learned)<1e-9,"bias-only trial changed Kp or missed its factor");
    cycle(J10TrialPhase::FaultHold);
    require(relieved.bias[j10Axis]==reduced,"fault hold changed the applied trial bias");

    ref.dq[j10Axis]=-.1;
    for(int n=0;n<100;++n) {
        const auto before=relieved.bias[j10Axis];
        cycle(J10TrialPhase::Raising); // Travel can already have a descending position reference.
        require(std::abs(relieved.bias[j10Axis]-before)<=base.integralSlew*.01+1e-10,"bias recovery slew exceeded");
    }
    require(std::abs(relieved.bias[j10Axis]-learned)<1e-9,"support bias was not recovered before landing");
}

void pid70J6TrialsUseOnlyTheirSelectedAdjustment() {
    static_assert(pid70J6Axis==R5StartupTurns::j6);
    constexpr int j=pid70J6Axis;
    Config c;c.ids=defaultIds;c.sign.fill(1);c.budget.fill(20);
    c.stanceKp.fill(60);c.stanceKd.fill(1.2);c.swingKp.fill(25);c.swingKd.fill(.4);
    require(pid70TrialConfigReady(c,Pid70Trial::J6Bias75),"P002 J6 PID70 fixture rejected");
    auto otherTrial=c;otherTrial.j10Trial=J10Trial::Bias75;
    require(!pid70TrialConfigReady(otherTrial,Pid70Trial::J6Bias75),"J6 combined trial accepted a simultaneous J10 adjustment");

    Servo normal(c),relief(c),backup(c);
    Reference ref;Replies feedback{};double time=0.;
    ref.q[j]=.05;
    const auto tick=[&](bool raising=false,bool faultHold=false) {
        time+=.01;
        const auto baseline=normal.update(ref,feedback,.01,time,1.);
        const auto biasFrames=relief.update(ref,feedback,.01,time,1.,{},fullRigidity(),nullptr,
            J10TrialPhase::Inactive,{Pid70Trial::J6Bias75,raising,faultHold});
        const auto kpFrames=backup.update(ref,feedback,.01,time,1.,{},fullRigidity(),nullptr,
            J10TrialPhase::Inactive,{Pid70Trial::J6Kp28,raising,faultHold});
        for(int axis=0;axis<16;++axis)if(axis!=j)
            require(baseline[axis]==biasFrames[axis]&&baseline[axis]==kpFrames[axis],"PID70 trial changed another axis");
    };
    for(int n=0;n<500;++n)tick();
    const double learned=normal.bias[j];
    require(std::abs(learned-6.)<1e-9&&relief.bias[j]==learned&&backup.bias[j]==learned,
            "J6 support fixture or baseline bias changed");

    ref.swing=j/4;ref.load[j/4]=0.;ref.q[j]=-.2;ref.dq[j]=-.1;
    for(int n=0;n<100;++n) {
        const double prior=relief.j6LiftBiasDelta();
        tick(true);
        require(std::abs(relief.j6LiftBiasDelta()-prior)<=c.integralSlew*.01+1e-10,"J6 bias entry exceeded slew");
    }
    const double delta=relief.j6LiftBiasDelta();
    require(std::abs(delta+.25*learned)<1e-9&&std::abs(relief.bias[j]-.75*learned)<1e-9,
            "reverse bias did not decrease in J6's negative lift direction");
    require(relief.wireKp[j]==25&&relief.wireKd[j]==.4,"bias trial changed J6 gains");
    require(backup.wireKp[j]==28&&backup.wireKd[j]==.4&&backup.bias[j]==learned&&backup.j6LiftBiasDelta()==0,
            "backup was not solely a J6 swing Kp change");
    require(std::abs(relief.predicted[j]-normal.predicted[j]-delta)<1e-9,"J6 delta not included in torque prediction");
    tick(false,true);
    require(relief.j6LiftBiasDelta()==delta,"fault hold changed the applied J6 bias");

    ref.dq[j]=.1;
    for(int n=0;n<100;++n) {
        const double prior=relief.j6LiftBiasDelta();
        tick(true); // Descent can begin while the reference is still in travel.
        require(std::abs(relief.j6LiftBiasDelta()-prior)<=c.integralSlew*.01+1e-10,"J6 bias recovery exceeded slew");
    }
    require(relief.bias[j]==learned&&relief.j6LiftBiasDelta()==0,"J6 bias was not restored before landing");

    Servo aiding(c);Reference supported;supported.q[j]=-.05;
    for(int n=0;n<500;++n)aiding.update(supported,feedback,.01,n*.01,1.);
    require(std::abs(aiding.bias[j]+6.)<1e-9,"J6 same-direction bias fixture not established");
    ref.dq[j]=-.1;
    aiding.update(ref,feedback,.01,5.,1.,{},fullRigidity(),nullptr,J10TrialPhase::Inactive,{Pid70Trial::J6Bias75,true,false});
    require(aiding.j6LiftBiasDelta()==0.,"J6 trial changed bias that aids lifting");
}

void pid70J2BiasTrialCapsAndRestores() {
    constexpr int j=pid70J2Axis;
    constexpr std::pair<double,double> cases[]={{-6.,1.20},{-3.,.75},{6.,0.}};
    for(const auto& [learned,expected]:cases) {
        Config c;c.ids=defaultIds;c.sign.fill(1);c.budget.fill(20);
        c.stanceKp.fill(60);c.stanceKd.fill(1.2);c.swingKp.fill(25);c.swingKd.fill(.4);
        c.integralLimit=std::abs(learned);
        require(pid70TrialConfigReady(c,Pid70Trial::J2Bias75),"P002 J2 PID70 fixture rejected");
        auto changed=c;changed.swingKp[j]=26.;
        require(!pid70TrialConfigReady(changed,Pid70Trial::J2Bias75)&&pid70TrialConfigReady(changed,Pid70Trial::J6Bias75),
                "PID70 trial did not check the selected joint's gains");

        Servo normal(c),relief(c);
        Reference ref;Replies feedback{};double time=0.;
        ref.q[j]=std::copysign(.05,learned);
        const auto tick=[&](bool raising=false,bool faultHold=false) {
            time+=.01;
            const auto baseline=normal.update(ref,feedback,.01,time,1.);
            const auto adjusted=relief.update(ref,feedback,.01,time,1.,{},fullRigidity(),nullptr,
                J10TrialPhase::Inactive,{Pid70Trial::J2Bias75,raising,faultHold});
            for(int axis=0;axis<16;++axis)if(axis!=j)
                require(baseline[axis]==adjusted[axis],"J2 trial changed another axis");
        };
        for(int n=0;n<500;++n)tick();
        require(normal.bias[j]==learned&&relief.bias[j]==learned,"J2 support fixture did not learn the expected bias");

        ref.swing=j/4;ref.load[j/4]=0.;ref.q[j]=.2;ref.dq[j]=.1;
        for(int n=0;n<100;++n) {
            const double prior=relief.j2LiftBiasDelta();
            tick(true);
            require(std::abs(relief.j2LiftBiasDelta()-prior)<=c.integralSlew*.01+1e-10,"J2 bias entry exceeded slew");
        }
        const double delta=relief.j2LiftBiasDelta();
        require(std::abs(delta-expected)<1e-9&&relief.j6LiftBiasDelta()==0.,"J2 bias cap, fraction or direction is wrong");
        require(relief.wireKp[j]==25.&&relief.wireKd[j]==.4,"bias trial changed J2 gains");
        require(std::abs(relief.predicted[j]-normal.predicted[j]-delta)<1e-9,"J2 delta was omitted from torque prediction");
        tick(false,true);
        require(relief.j2LiftBiasDelta()==delta,"fault hold changed the applied J2 bias");

        ref.dq[j]=-.1;
        for(int n=0;n<61;++n) {
            const double prior=relief.j2LiftBiasDelta();
            tick(true); // Descent can begin during travel.
            require(std::abs(relief.j2LiftBiasDelta()-prior)<=c.integralSlew*.01+1e-10,"J2 bias recovery exceeded slew");
        }
        require(relief.bias[j]==learned&&relief.j2LiftBiasDelta()==0.,"J2 support bias was not restored before landing");
    }
}

void pid70FrontTrialMatchesBothSingleLegTrials(Pid70Trial trial) {
    Config c;c.ids=defaultIds;c.sign.fill(1);c.budget.fill(20);
    c.stanceKp.fill(60);c.stanceKd.fill(1.2);c.swingKp.fill(25);c.swingKd.fill(.4);
    require(pid70TrialConfigReady(c,trial),"combined trial rejected P002 gains");
    auto otherTrial=c;otherTrial.j10Trial=J10Trial::Bias75;
    require(!pid70TrialConfigReady(otherTrial,trial),"combined trial accepted a J10 adjustment");
    for(int axis:{pid70J2Axis,pid70J6Axis}) {
        auto changed=c;changed.swingKp[axis]=26.;
        require(!pid70TrialConfigReady(changed,trial),"combined trial ignored a selected joint's gains");
    }

    Servo normal(c),left(c),right(c),both(c);
    Reference ref;Replies feedback{};double time=0.;
    ref.q[pid70J2Axis]=-.05;ref.q[pid70J6Axis]=.05;
    const auto tick=[&](bool raising=false,bool faultHold=false) {
        time+=.01;
        const auto baseline=normal.update(ref,feedback,.01,time,1.);
        const auto leftFrames=left.update(ref,feedback,.01,time,1.,{},fullRigidity(),nullptr,
            J10TrialPhase::Inactive,{Pid70Trial::J2Bias75,raising,faultHold});
        const auto rightFrames=right.update(ref,feedback,.01,time,1.,{},fullRigidity(),nullptr,
            J10TrialPhase::Inactive,{Pid70Trial::J6Bias75,raising,faultHold});
        const auto bothFrames=both.update(ref,feedback,.01,time,1.,{},fullRigidity(),nullptr,
            J10TrialPhase::Inactive,{trial,raising,faultHold});
        require(bothFrames[pid70J2Axis]==leftFrames[pid70J2Axis]&&bothFrames[pid70J6Axis]==rightFrames[pid70J6Axis],
                "combined front trial differs from its single-leg components");
        for(int axis=0;axis<16;++axis)if(axis!=pid70J2Axis&&axis!=pid70J6Axis)
            require(bothFrames[axis]==baseline[axis],"combined front trial changed another axis");
    };
    for(int n=0;n<500;++n)tick();
    ref.swing=0;ref.load[0]=0.;ref.q[pid70J2Axis]=.2;ref.dq[pid70J2Axis]=.1;
    for(int n=0;n<100;++n)tick(true);
    require(std::abs(both.j2LiftBiasDelta()-1.20)<1e-9&&both.j6LiftBiasDelta()==0.,"front trial did not isolate the left swing");
    tick(false,true);
    require(std::abs(both.j2LiftBiasDelta()-1.20)<1e-9,"front trial changed left bias during hold");
    ref.dq[pid70J2Axis]=-.1;
    for(int n=0;n<61;++n)tick(true);
    require(both.j2LiftBiasDelta()==0.,"front trial did not restore left bias before landing");

    ref=Reference{};ref.swing=1;ref.load[1]=0.;ref.q[pid70J6Axis]=-.2;ref.dq[pid70J6Axis]=-.1;
    for(int n=0;n<100;++n)tick(true);
    require(std::abs(both.j6LiftBiasDelta()+1.5)<1e-9&&both.j2LiftBiasDelta()==0.,"front trial did not isolate the right swing");
    tick(false,true);
    require(std::abs(both.j6LiftBiasDelta()+1.5)<1e-9,"front trial changed right bias during hold");
    ref.dq[pid70J6Axis]=.1;
    for(int n=0;n<76;++n)tick(true);
    require(both.j6LiftBiasDelta()==0.,"front trial did not restore right bias before landing");
}

void pid70J14TrialCapsAndRestores() {
    constexpr int j=pid70J14Axis;
    constexpr std::pair<double,double> cases[]={{6.,1.80},{3.,1.05},{-6.,0.}};
    for(const auto& [learned,expected]:cases) {
        Config c;c.ids=defaultIds;c.sign.fill(1);c.budget.fill(20);
        c.stanceKp.fill(60);c.stanceKd.fill(1.2);c.swingKp.fill(25);c.swingKd.fill(.4);
        c.integralLimit=std::abs(learned);
        for(bool changeKp:{true,false}) {
            auto changed=c;
            if(changeKp)changed.swingKp[j]=26.;else changed.swingKd[j]=.5;
            require(!pid70TrialConfigReady(changed,Pid70Trial::ThreeLegBias)&&
                    pid70TrialConfigReady(changed,Pid70Trial::FrontBias75),"three-leg trial ignored J14 gains");
        }
        Servo normal(c),front(c),three(c);
        Reference ref;Replies feedback{};double time=0.;
        ref.q[j]=std::copysign(.05,learned);
        const auto tick=[&](bool raising=false,bool faultHold=false) {
            time+=.01;
            normal.update(ref,feedback,.01,time,1.);
            const auto frontFrames=front.update(ref,feedback,.01,time,1.,{},fullRigidity(),nullptr,
                J10TrialPhase::Inactive,{Pid70Trial::FrontBias75,raising,faultHold});
            const auto threeFrames=three.update(ref,feedback,.01,time,1.,{},fullRigidity(),nullptr,
                J10TrialPhase::Inactive,{Pid70Trial::ThreeLegBias,raising,faultHold});
            for(int axis=0;axis<16;++axis)if(axis!=j)
                require(threeFrames[axis]==frontFrames[axis],"J14 trial changed another axis");
        };
        for(int n=0;n<500;++n)tick();
        require(normal.bias[j]==learned&&three.bias[j]==learned,"J14 fixture did not learn the expected bias");
        ref.swing=j/4;ref.load[j/4]=0.;ref.q[j]=-.2;ref.dq[j]=-.1;
        for(int n=0;n<100;++n) {
            const double prior=three.j14LiftBiasDelta();
            tick(true);
            require(std::abs(three.j14LiftBiasDelta()-prior)<=c.integralSlew*.01+1e-10,"J14 entry exceeded slew");
        }
        const double delta=three.j14LiftBiasDelta();
        require(std::abs(delta+expected)<1e-9,"J14 fraction, cap or lift direction is wrong");
        require(three.wireKp[j]==25.&&three.wireKd[j]==.4,"J14 bias trial changed its gains");
        require(std::abs(three.predicted[j]-normal.predicted[j]-delta)<1e-9,"J14 delta was omitted from torque prediction");
        tick(false,true);
        require(three.j14LiftBiasDelta()==delta,"hold changed the applied J14 bias");
        ref.dq[j]=.1;
        for(int n=0;n<91;++n) {
            const double prior=three.j14LiftBiasDelta();
            tick(true);
            require(std::abs(three.j14LiftBiasDelta()-prior)<=c.integralSlew*.01+1e-10,"J14 recovery exceeded slew");
        }
        require(three.j14LiftBiasDelta()==0.&&three.bias[j]==learned,"J14 bias was not restored before landing");
        ref.dq[j]=-.1;
        for(int n=0;n<100;++n)tick(true);
        JointMask released{};released[j]=true;
        three.update(ref,feedback,.01,time+.01,1.,released,fullRigidity(),nullptr,
            J10TrialPhase::Inactive,{Pid70Trial::ThreeLegBias,true,false});
        require(three.j14LiftBiasDelta()==0.&&three.wireKp[j]==0.&&three.wireTorque[j]==0.,
                "released J14 retained its trial bias");
    }
}

void pid70All35TrialsUseTheirOwnFractionAndCap() {
    constexpr std::pair<double,double> cases[]={{6.,1.80},{3.,1.05},{-6.,0.}};
    for(int j:{pid70J2Axis,pid70J6Axis,pid70J14Axis}) {
        const double direction=j==pid70J2Axis?1.:-1.;
        for(const auto& [opposition,expected]:cases) {
            Config c;c.ids=defaultIds;c.sign.fill(1);c.budget.fill(20);
            c.stanceKp.fill(60);c.stanceKd.fill(1.2);c.swingKp.fill(25);c.swingKd.fill(.4);
            c.integralLimit=std::abs(opposition);
            require(pid70TrialConfigReady(c,Pid70Trial::ThreeLegBias35),"35% fixture rejected P002 gains");
            auto wrongKp=c;wrongKp.swingKp[j]=26.;
            auto wrongKd=c;wrongKd.swingKd[j]=.5;
            require(!pid70TrialConfigReady(wrongKp,Pid70Trial::ThreeLegBias35)&&
                    !pid70TrialConfigReady(wrongKd,Pid70Trial::ThreeLegBias35),"35% trial ignored a selected joint's gains");
            const double learned=-direction*opposition;
            Servo normal(c),adjusted(c);
            Reference ref;Replies feedback{};double time=0.;
            ref.q[j]=std::copysign(.05,learned);
            const auto tick=[&](bool raising=false,bool hold=false) {
                time+=.01;
                const auto baseline=normal.update(ref,feedback,.01,time,1.);
                const auto frames=adjusted.update(ref,feedback,.01,time,1.,{},fullRigidity(),nullptr,
                    J10TrialPhase::Inactive,{Pid70Trial::ThreeLegBias35,raising,hold});
                for(int axis=0;axis<16;++axis)if(axis!=j)
                    require(frames[axis]==baseline[axis],"35% trial changed another joint");
            };
            for(int n=0;n<500;++n)tick();
            require(normal.bias[j]==learned&&adjusted.bias[j]==learned,"35% support fixture failed");
            ref.swing=j/4;ref.load[j/4]=0.;ref.q[j]=direction*.2;ref.dq[j]=direction*.1;
            for(int n=0;n<100;++n) {
                const double prior=adjusted.bias[j];
                tick(true);
                require(std::abs(adjusted.bias[j]-prior)<=c.integralSlew*.01+1e-10,"35% entry exceeded slew");
            }
            const double delta=adjusted.bias[j]-normal.bias[j];
            require(std::abs(delta-direction*expected)<1e-9,"35% trial used the wrong fraction, cap or sign");
            require(adjusted.wireKp[j]==25.&&adjusted.wireKd[j]==.4,"35% trial changed PD gains");
            require(std::abs(adjusted.predicted[j]-normal.predicted[j]-delta)<1e-9,"35% delta omitted from torque prediction");
            const double held=adjusted.bias[j];
            tick(false,true);
            require(adjusted.bias[j]==held,"35% hold changed the applied bias");
            ref.dq[j]=-direction*.1;
            for(int n=0;n<91;++n) {
                const double prior=adjusted.bias[j];
                tick(true);
                require(std::abs(adjusted.bias[j]-prior)<=c.integralSlew*.01+1e-10,"35% recovery exceeded slew");
            }
            require(adjusted.bias[j]==learned&&adjusted.j2LiftBiasDelta()==0.&&
                    adjusted.j6LiftBiasDelta()==0.&&adjusted.j14LiftBiasDelta()==0.,"35% bias was not restored before landing");
        }
    }
}

void pid70ReferenceGuardsDirectionAndRecovery() {
    Config c;c.budget.fill(20);
    for(const auto trial:{Pid70Trial::J2Bias75,Pid70Trial::J6Bias75,Pid70Trial::J6Kp28}) {
        const auto joint=pid70Joint(trial);
        const int j=joint.axis;
        Reference lift;lift.swing=j/4;lift.load[j/4]=0.;lift.phase="travel";lift.q[j]=joint.liftDirection*69.5*deg;
        Reference lower=lift;lower.phase="lower";lower.q[j]=joint.liftDirection*.4;
        std::vector<Reference> refs(97,lower);refs.insert(refs.begin(),lift);
        validatePid70Reference(refs,c,trial);
        refs.resize(10);
        if(trial==Pid70Trial::J6Kp28)validatePid70Reference(refs,c,trial);
        else rejects([&]{validatePid70Reference(refs,c,trial);});
        refs.resize(98,lower);
        refs.front().q[j]*=-1.;
        rejects([&]{validatePid70Reference(refs,c,trial);});
    }
    std::vector<Reference> front;
    for(const auto trial:{Pid70Trial::J2Bias75,Pid70Trial::J6Bias75}) {
        const auto joint=pid70Joint(trial);
        Reference lift;lift.swing=joint.axis/4;lift.load[joint.axis/4]=0.;lift.phase="travel";
        lift.q[joint.axis]=joint.liftDirection*69.5*deg;
        front.push_back(lift);
        auto lower=lift;lower.phase="lower";lower.q[joint.axis]=joint.liftDirection*.4;
        front.insert(front.end(),97,lower);
    }
    validatePid70Reference(front,c,Pid70Trial::FrontBias75);
    for(int component=0;component<2;++component) {
        const int offset=component*98,axis=component==0?pid70J2Axis:pid70J6Axis;
        auto invalid=front;invalid[offset].q[axis]*=-1.;
        rejects([&]{validatePid70Reference(invalid,c,Pid70Trial::FrontBias75);});
        invalid=front;invalid.erase(invalid.begin()+offset+10,invalid.begin()+offset+98);
        rejects([&]{validatePid70Reference(invalid,c,Pid70Trial::FrontBias75);});
    }
    auto three=front;
    const auto rearStart=three.size();
    const auto rearJoint=pid70Joint(Pid70Trial::ThreeLegBias,pid70J14Axis);
    Reference rearLift;rearLift.swing=rearJoint.axis/4;rearLift.load[rearJoint.axis/4]=0.;rearLift.phase="travel";
    rearLift.q[rearJoint.axis]=rearJoint.liftDirection*69.5*deg;
    three.push_back(rearLift);
    auto rearLower=rearLift;rearLower.phase="lower";rearLower.q[rearJoint.axis]=rearJoint.liftDirection*.4;
    three.insert(three.end(),97,rearLower);
    validatePid70Reference(three,c,Pid70Trial::ThreeLegBias);
    validatePid70Reference(three,c,Pid70Trial::ThreeLegBias35);
    constexpr int axes[]={pid70J2Axis,pid70J6Axis,pid70J14Axis};
    for(int component=0;component<3;++component) {
        auto invalid=three;invalid[component*98].q[axes[component]]*=-1.;
        rejects([&]{validatePid70Reference(invalid,c,Pid70Trial::ThreeLegBias);});
        rejects([&]{validatePid70Reference(invalid,c,Pid70Trial::ThreeLegBias35);});
        invalid=three;
        invalid.erase(invalid.begin()+component*98+81,invalid.begin()+(component+1)*98);
        rejects([&]{validatePid70Reference(invalid,c,Pid70Trial::ThreeLegBias35);});
    }
    // Eighty samples cover the old 25% relief, but cannot restore the J14 35% cap.
    three.erase(three.begin()+rearStart+1+80,three.end());
    rejects([&]{validatePid70Reference(three,c,Pid70Trial::ThreeLegBias);});
}

void startupGuardsAllAxes() {
    Config base;base.ids=defaultIds;base.sign.fill(1);base.zero.fill(1.);
    base.calibrated=base.directionsValid=true;
    base.stanceKp.fill(60);base.stanceKd.fill(1.2);
    base.swingKp.fill(20);base.swingKd.fill(.4);base.budget.fill(20);
    Replies stop{};for(int j=0;j<16;++j)stop[j].outputRad=base.zero[j];
    JointMask fresh{};fresh.fill(true);
    for(int j=0;j<16;++j) {
        const double limit=(j%4==1?70.:90.)*deg;
        for(int sign:{-1,1})for(int turns:{-1,0,1}) {
            auto c=base;auto stopped=stop;c.sign[j]=sign;
            const double expected=base.zero[j]+turns*R5StartupTurns::turn;
            stopped[j].outputRad=expected+sign*(-5*deg);
            R5StartupTurns startup(c,stopped,stopped);
            for(int k=0;k<16;++k)require(c.zero[k]==(k==j?expected:base.zero[k]),"incorrect session zero");
            const auto model=modelPosition(stopped,c);
            require(std::abs(model[j]+5*deg)<1e-12,"model used the wrong encoder turn");
            require(R5StartupTurns::invalidHomeAxis(c,model,model,fresh)==-1,"valid re-home rejected");
            Servo servo(c);Reference atStop;atStop.q=model;
            const auto first=servo.update(atStop,stopped,.01,.0,0.);
            require(first[j]==command(c.ids[j],stopped[j].outputRad,0,0,0,0),"first FOC frame moved from STOP");
            const auto zero=servo.update(Reference{},stopped,.01,.01,.01);
            require(zero[j]==command(c.ids[j],expected,0,.6,.012,0),"HOME used a different turn");
            auto jumped=stopped;jumped[j].outputRad+=sign*R5StartupTurns::turn;
            auto stale=fresh;stale[j]=false;
            startup.observe(jumped,stale,c);
            rejects([&]{startup.observe(jumped,fresh,c);});
            require(R5StartupTurns::invalidHomeAxis(c,model,model,stale)==j,"stale home accepted");
        }
        auto c=base;auto bad=stop;
        bad[j].outputRad+=limit+.01;
        rejects([&]{R5StartupTurns startup(c,bad,bad);});
        const auto invalid=modelPosition(bad,c);
        require(R5StartupTurns::invalidHomeAxis(c,invalid,Joints{},fresh)==j,"invalid feedback accepted");
        require(R5StartupTurns::invalidHomeAxis(c,Joints{},invalid,fresh)==j,"invalid prior target accepted");
        bad=stop;bad[j].outputRad-=2*R5StartupTurns::turn;
        rejects([&]{R5StartupTurns startup(c,bad,bad);});
        bad=stop;bad[j].speedRadS=-.11;
        rejects([&]{R5StartupTurns startup(c,stop,bad);});
        rejects([&]{R5StartupTurns startup(c,bad,stop);});
        bad=stop;bad[j].outputRad+=.51*deg;
        rejects([&]{R5StartupTurns startup(c,stop,bad);});
        bad[j].outputRad=std::numeric_limits<double>::quiet_NaN();
        rejects([&]{R5StartupTurns startup(c,stop,bad);});
    }
    // Keep both historical J6 zero representations covered.
    const double low=.058245856034811361,high=low+R5StartupTurns::turn;
    for(double saved:{low,high})for(double actualZero:{low,high}) {
        auto session=base;auto measured=stop;
        session.zero[5]=saved;
        const double delta=(actualZero==low?-5.:-45.122)*deg;
        measured[5].outputRad=actualZero+delta;
        R5StartupTurns turns(session,measured,measured);
        require(std::abs(session.zero[5]-actualZero)<1e-12,"J6 historical branch changed");
        require(std::abs(modelPosition(measured,session)[5]-delta)<1e-12,"J6 historical angle changed");
    }
    auto c=base;auto bad=stop;
    bad[0].outputRad-=R5StartupTurns::turn;bad[15].outputRad+=im6014::pi;
    rejects([&]{R5StartupTurns startup(c,bad,bad);});
    require(c.zero==base.zero,"rejected J16 partially changed J1 zero");
    c.limitsValid=true;c.lower.fill(-20*deg);c.upper.fill(20*deg);
    bad=stop;bad[2].outputRad+=21*deg;
    rejects([&]{R5StartupTurns startup(c,bad,bad);});
    c.lower.fill(-400*deg);c.upper.fill(400*deg);bad[2].outputRad+=70*deg;
    rejects([&]{R5StartupTurns startup(c,bad,bad);});
}
void startupDecember14Regression() {
    // Dec 14: reconstruct J1/J10/J11 raw angles from the first ENABLE feedback
    // counts, not a claim that the unlogged STOP samples were identical.
    const int axes[]={0,9,10};
    const int counts[][3]={{-74947,-18058,-25870},{-73213,-30870,-21827}};
    const double expected[][3]={{-.19833,30.46827,-6.99046},{1.30564,19.35589,-10.49712}};
    for(int run=0;run<2;++run) {
        Config c;c.ids=defaultIds;c.sign.fill(1);c.sign[10]=-1;c.calibrated=c.directionsValid=true;
        c.zero[0]=5.1521015456388639;c.zero[9]=5.478052279106751;c.zero[10]=5.7695595933;
        c.zero[5]=.058245856034811361;
        Replies stop{};
        for(int k=0;k<3;++k)stop[axes[k]].outputRad=counts[run][k]*R5StartupTurns::turn/(32768.*im6014::ratio);
        stop[5].outputRad=run==0?5.8078329185546567:5.6846098565804208;
        const auto saved=c.zero;
        R5StartupTurns startup(c,stop,stop);
        const auto start=modelPosition(stop,c);
        require(c.zero[5]==saved[5]+R5StartupTurns::turn,"J6 positive turn lost");
        for(int k=0;k<3;++k) {
            const int j=axes[k];
            require(c.zero[j]==saved[j]-R5StartupTurns::turn,"wrong simultaneous negative turn");
            require(std::abs(start[j]/deg-expected[run][k])<.001,"December startup angle mismatch");
            for(int n=0;n<=100;++n) {
                const auto ref=interpolate(start,Joints{},n/100.);
                require(std::abs(ref[j])<=std::abs(start[j])+1e-12,"unexpected HOME excursion");
                require(std::abs(c.zero[j]+c.sign[j]*ref[j]-stop[j].outputRad)<31*deg,"long HOME path");
            }
        }
    }
}
}
int main() {
    try {
        // Pure read-only filesystem cases. No access to the production latch.
        require(!motorStopEntryBlocks(""),"missing latch should allow motion");
        require(motorStopEntryBlocks("/dev/null"),"present latch must block motion");
        require(motorStopEntryBlocks("/dev/null/unreadable"),"ENOTDIR must fail closed");
        plans();
        freePlans();
        freeV3Plans();
        singleSwingPlansAndConfiguration();
        singleSwingP003OverrideAndHold();
        protocol();
        j10TrialsKeepOtherAxesAndSupportMemory();
        pid70J6TrialsUseOnlyTheirSelectedAdjustment();
        pid70J2BiasTrialCapsAndRestores();
        pid70FrontTrialMatchesBothSingleLegTrials(Pid70Trial::FrontBias75);
        pid70FrontTrialMatchesBothSingleLegTrials(Pid70Trial::ThreeLegBias);
        pid70J14TrialCapsAndRestores();
        pid70All35TrialsUseTheirOwnFractionAndCap();
        pid70ReferenceGuardsDirectionAndRecovery();
        startupGuardsAllAxes();
        startupDecember14Regression();
        std::cout<<"PASS R5 stage plan, continuation, J2/J6/J10/J14 trials and 16-axis startup contracts\n";
        return 0;
    } catch(const std::exception& e) {
        std::cerr<<e.what()<<'\n';
        return 1;
    }
}
