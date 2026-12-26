// 功能与用途：自动化回归：检查控制器的支撑补偿、停稳门和回零控制数学，用于板端或隔离测试环境中的功能验证。
// Pure controller math/plan checks. No Buses instance, ports, or motor I/O.
#include "../support.hpp"
#include "../home_recovery.hpp"
#include "../joint_diagnostic.hpp"
#include "../runtime_fault.hpp"
#include <stdexcept>
using namespace r4;
namespace {
void require(bool yes,const char* message){if(!yes)throw std::runtime_error(message);}
Config config() {
    Config c;c.ids=defaultIds;c.sign.fill(1);c.lower.fill(-3);c.upper.fill(3);
    c.stanceKp.fill(30);c.swingKp.fill(20);c.stanceKd.fill(.6);c.swingKd.fill(.4);c.budget.fill(10);
    return c;
}
void boundedMemoryAndFreeze() {
    auto c=config();c.integralLimit=.25;
    Servo servo(c);Reference ref;Replies feedback{};ref.q.fill(.05);
    double time=0,previous=0;
    for(int n=0;n<1000;++n) {
        time+=.01;servo.update(ref,feedback,.01,time,1);
        require(std::abs(servo.bias[0])<=.25+1e-12,"integral magnitude exceeded bound");
        require(std::abs(servo.bias[0]-previous)<=c.integralSlew*.01+1e-12,"integral slew exceeded bound");
        previous=servo.bias[0];
    }
    require(std::abs(previous-.25)<1e-9,"static load memory did not reach configured bound");
    ref.load[0]=0;ref.q[0]=-.05;
    servo.update(ref,feedback,.01,time+.01,1);
    require(servo.bias[0]==previous,"swing error modified support memory");
    require(std::string(servo.integralState[0])=="swing_freeze","swing freeze not recorded");
    ref.load[0]=1;ref.dq[0]=10*deg;
    for(int n=0;n<100;++n){time+=.01;servo.update(ref,feedback,.01,time+.01,1);}
    require(servo.bias[0]==previous,"moving reference modified support memory");
    ref.dq[0]=0;
    for(int n=0;n<100;++n){time+=.01;servo.update(ref,feedback,.01,time+.01,1);}
    require(servo.bias[0]<previous,"bounded memory could not unwind after error reversal");
}
void headroomAndFault() {
    auto c=config();Servo servo(c);Reference ref;Replies feedback{};
    ref.q.fill(.02);ref.tau.fill(7);
    for(int n=0;n<3000;++n) {
        servo.update(ref,feedback,.01,n*.01,1);
        require(servo.predicted[0]<=8.5+1e-9,"integrator consumed reserved headroom");
    }
    require(std::string(servo.integralState[0])=="headroom_freeze","anti-windup not reported");
    ref.q.fill(1);
    bool rejected=false;try{servo.update(ref,feedback,.01,31,1);}catch(const SafetyFault&){rejected=true;}
    require(rejected,"total torque fault guard was weakened");
}
void admittedBoundaries() {
    auto c=config();std::vector<Reference> refs(3);refs[1].load[0]=0;refs[1].q[0]=.001;
    auto plan=supportPlan(refs,c);
    require(plan.after[0]==1&&plan.after[2]==2,"pre-lift/final gates missing");
    refs[0].dq[0]=2*deg;
    bool rejected=false;try{supportPlan(refs,c);}catch(const std::runtime_error&){rejected=true;}
    require(rejected,"moving reference was admitted as a hold boundary");
    refs[0].dq[0]=0;refs[0].load[1]=0;
    rejected=false;try{supportPlan(refs,c);}catch(const std::runtime_error&){rejected=true;}
    require(rejected,"mid-swing unloading was admitted as an all-support gate");
}
void feedbackReadiness() {
    auto c=config();Servo servo(c);Reference ref;Replies feedback{};
    for(int n=0;n<100;++n)servo.update(ref,feedback,.01,n*.01,1);
    require(supportReadiness(ref,feedback,servo,c).good(c),"stationary unloaded joint feedback rejected");
    feedback[3].torqueNm=9;
    require(!supportReadiness(ref,feedback,servo,c).good(c),"measured torque headroom ignored");
    feedback[3].torqueNm=0;feedback[5].speedRadS=3*deg;
    require(!supportReadiness(ref,feedback,servo,c).good(c),"actual joint velocity ignored");
    feedback[5].speedRadS=0;feedback[9].outputRad=1*deg;
    require(!supportReadiness(ref,feedback,servo,c).good(c),"position error ignored");
}
void unlimitedHomeAndStrictGaitBounds() {
    auto c=config();c.jointAngleLimits=true;c.lower[9]=-10*deg;c.upper[9]=82*deg;
    Joints start{};start[9]=-25*deg;start[5]=2*im6014::pi+.1;
    HomeReturnBounds home(start,c,true);
    require(home.active(),"home must ignore operating angle limits from startup");
    home.target(start,c,"ENABLE");home.feedback(start,c,"ENABLE");
    for(int n=1;n<=100;++n) {
        const auto q=interpolate(start,Joints{},n/100.);
        home.target(q,c,"RETURN_HOME");home.feedback(q,c,"RETURN_HOME");
    }
    require(home.active(),"angle limits restored before HOME verification");
    home.target(Joints{},c,"VERIFY_HOME");home.feedback(Joints{},c,"VERIFY_HOME");
    home.complete(Joints{},c);
    require(!home.active(),"verified home did not restore operating limits");
    bool rejected=false;try{home.feedback(start,c,"WAIT");}catch(const std::runtime_error&){rejected=true;}
    require(rejected,"strict feedback range not restored after home");
    rejected=false;try{home.target(start,c,"CSV");}catch(const std::runtime_error&){rejected=true;}
    require(rejected,"gait target limit was removed");
    rejected=false;try{HomeReturnBounds run(start,c,false);}catch(const std::runtime_error&){rejected=true;}
    require(rejected,"standalone run/hold gained a home exception");
    home.begin();home.target(start,c,"RETURN_HOME");home.feedback(start,c,"CURRENT_HOLD");
    rejected=false;try{home.target(Joints{},c,"CSV");}catch(const std::runtime_error&){rejected=true;}
    require(rejected,"unverified home hold admitted a gait");
    rejected=false;try{home.complete(start,c);}catch(const std::runtime_error&){rejected=true;}
    require(rejected,"home completed before reaching calibrated zero");
    auto invalid=start;invalid[1]=std::numeric_limits<double>::quiet_NaN();
    rejected=false;try{HomeReturnBounds bad(invalid,c,true);}catch(const std::runtime_error&){rejected=true;}
    require(rejected,"nonfinite startup data admitted");
    rejected=false;try{home.target(invalid,c,"RETURN_HOME");}catch(const std::runtime_error&){rejected=true;}
    require(rejected,"nonfinite home target admitted");
    rejected=false;try{home.feedback(invalid,c,"RETURN_HOME");}catch(const std::runtime_error&){rejected=true;}
    require(rejected,"nonfinite home feedback admitted");
}
void manualReleaseIsolatesEveryAxisAndRelocksCurrentAngle() {
    auto c=config();
    for(int axis=0;axis<16;++axis) {
        Servo normal(c),servo(c);Reference ref;Replies feedback{};JointRelease plan;
        ref.q.fill(.01);const auto original=ref.q;
        // Seed load memory, then prove the unselected frame bytes do not change.
        for(int n=0;n<30;++n){normal.update(ref,feedback,.01,n*.01,1);servo.update(ref,feedback,.01,n*.01,1);}
        const auto expected=normal.update(ref,feedback,.01,.3,1);
        JointMask selected{};selected[axis]=true;Joints actual{};
        plan.release(selected,actual,ref);
        auto scales=plan.update(actual,.3,ref);
        const auto frames=servo.update(ref,feedback,.01,.3,1,plan.released,scales);
        for(int j=0;j<16;++j) {
            if(j==axis) {
                require(frames[j]==command(c.ids[j],0,0,0,0,0),"released axis is not a zero-torque FOC frame");
                require(servo.bias[j]==0&&servo.predicted[j]==0,"released load compensation survived");
            } else {
                require(frames[j]==expected[j],"unselected motor PD frame changed");
                require(ref.q[j]==original[j]&&scales[j]==1,"unselected target/gain changed");
            }
        }
        // Manual movement follows feedback without generating any torque demand.
        actual[axis]=2.;feedback[axis].outputRad=2.;feedback[axis].speedRadS=1;
        scales=plan.update(actual,.5,ref);
        servo.update(ref,feedback,.01,.5,1,plan.released,scales);
        require(servo.predicted[axis]==0&&servo.wireTorque[axis]==0,"manual displacement generated PD torque");
        plan.release(selected,actual,ref);require(plan.origin[axis]==0,"repeat release reset angle origin");
        feedback[axis].speedRadS=0;
        const auto changed=plan.lock(selected,actual,1.,ref);servo.resetAxis(axis);
        require(changed[axis]&&ref.q[axis]==2.,"relock did not capture current angle");
        scales=plan.update(actual,1.,ref);require(scales[axis]==0,"relock snapped to full gain");
        scales=plan.update(actual,1.5,ref);require(std::abs(scales[axis]-.5)<1e-12,"relock gain ramp wrong");
        scales=plan.update(actual,2.,ref);require(scales[axis]==1&&!plan.anyRelocking(),"relock did not finish");
        require(ref.q[axis]==2.&&plan.homeRequired,"relock restored old target or skipped home requirement");
        plan.lock(selected,Joints{},3.,ref);require(ref.q[axis]==2.,"repeat lock rebased an already locked axis");
    }
    JointRelease plan;Reference held;JointMask pair{};pair[1]=pair[3]=true;
    plan.release(pair,Joints{},held);JointMask one{};one[1]=true;
    plan.lock(one,Joints{},1.,held);
    require(!plan.released[1]&&plan.released[3],"partial relock changed another released joint");
}
void allJointAnglesUnrestrictedButFinite() {
    auto c=config();c.lower.fill(-.01);c.upper.fill(.01);
    require(!c.jointAngleLimits,"angle checks must default to disabled");
    for(int axis=0;axis<16;++axis) {
        Joints held{};held[axis]=4*im6014::pi;
        bounds(held,c,"startup/feedback");
        HomeReturnBounds hold(held,c,false);hold.feedback(held,c,"MANUAL_RELEASE");
        bounds(held,c,"diagnostic/trajectory target");
        auto invalid=held;invalid[axis]=std::numeric_limits<double>::infinity();
        bool rejected=false;try{bounds(invalid,c,"feedback");}catch(const std::runtime_error&){rejected=true;}
        require(rejected,"nonfinite position admitted with angle checks off");
    }
    c.jointAngleLimits=true;Joints outside{};outside[13]=60*deg;
    bool rejected=false;try{bounds(outside,c,"explicit opt-in");}catch(const std::runtime_error&){rejected=true;}
    require(rejected,"explicitly enabled bounds were ignored");
}
void releasedAxisBypassesPDWhileSupportFaultPolicyStaysStrict() {
    auto c=config();Servo servo(c);Reference ref;Replies feedback{};
    JointMask released{};released[0]=true;ref.q[0]=50;ref.tau[0]=9;
    const auto frames=servo.update(ref,feedback,.01,1,1,released);
    require(frames[0]==command(c.ids[0],0,0,0,0,0),"released PD/feedforward is still active");
    for(int j=1;j<16;++j)require(servo.wireKp[j]==c.stanceKp[j]&&servo.wireKd[j]==c.stanceKd[j],"support axis lost motor-side PD");
    bool rejected=false;try{servo.update(ref,feedback,.01,2,1);}catch(const std::runtime_error&){rejected=true;}
    require(rejected,"formal default budget fault was disabled");
    ref.q[1]=1;rejected=false;
    try{servo.update(ref,feedback,.01,3,1,released);}catch(const std::runtime_error&){rejected=true;}
    require(rejected,"manual release disabled support-axis budget faults");
}
void antiFoldPreloadBoundaries() {
    auto c=config();std::vector<Reference> refs(1101);
    for(std::size_t i=0;i<refs.size();++i) {
        auto& r=refs[i];r.t=i*.01;
        if(i==1100){r.phase="ANTIFOLD_C_COMPLETE_HOLD";continue;}
        if(i<300){r.phase="ANTIFOLD_C_HOME";continue;}
        const auto h=(i-300)/400,local=(i-300)%400;const bool groupA=h%2==0;
        r.phase=std::string("ANTIFOLD_C_")+(local<50?"PRELOAD_":local<385?"SWING_":"LANDED_")+(groupA?"A":"B");
        if(local>0&&local<50)r.dq[1]=2*deg; // moving preload may not be a gate.
        if(local>=50&&local<385)for(int l=0;l<4;++l)if(groupA?(l==0||l==3):(l==1||l==2))r.load[l]=0;
    }
    auto plan=supportPlan(refs,c,"R4_2-1");
    require(plan.after[299]==1&&plan.after[699]==1&&plan.after.back()==2,"anti-fold gates not before PRELOAD");
    require(plan.after[349]==0&&plan.after[749]==0,"moving preload was split by a gate");
    refs[699].dq[1]=2*deg;
    bool rejected=false;try{supportPlan(refs,c,"R4_2-1");}catch(const std::runtime_error&){rejected=true;}
    require(rejected,"moving half boundary was admitted");
    refs[699].dq[1]=0;refs[350].load={{1,1,1,1}};
    rejected=false;try{supportPlan(refs,c,"R4_2-1");}catch(const std::runtime_error&){rejected=true;}
    require(rejected,"anti-fold schedule mismatch was admitted");
}
void recoverableFaultFreezesWithoutRebasingOrClearingRelease() {
    RuntimeFaultHold fault;Reference validated;validated.q[1]=.12;validated.dq[1]=.2;validated.tau[1]=1;
    JointRelease manual;JointMask selected{};selected[5]=true;Joints actual{};
    manual.release(selected,actual,validated);
    const Loads gains{{1,.6,1,0}};
    require(fault.note("scheduler gap",1.,validated,gains),"first fault not recorded");
    require(fault.active&&fault.frozen.q[1]==.12,"last validated target was not retained");
    require(largestSpeed(fault.frozen.dq)==0&&fault.frozen.tau[1]==0,"motion velocity/feedforward survived fault hold");
    require(fault.frozen.load==gains,"fault hold changed current leg gain weights");
    auto later=validated;later.q[1]=2.;
    require(fault.note("CH1 lost",2.,later,Loads{{0,0,0,0}}),"second fault not recorded");
    require(fault.frozen.q[1]==.12&&fault.frozen.load==gains,"later errors rebased hold or changed gains");
    require(fault.firstReason=="scheduler gap"&&fault.lastReason=="CH1 lost"&&fault.count==2,"fault evidence lost");
    require(manual.released[5]&&manual.homeRequired,"fault handling cleared user's release mask");
}
void freshSafetyFeedbackSurvivesPartialChannelFailure() {
    auto c=config();Replies feedback{};JointMask fresh{};
    // A valid early reply on a subsequently quarantined channel still carries
    // its own safety status; missing later replies must not erase that fact.
    feedback[0].id=c.ids[0];feedback[0].mode=1;feedback[0].voltage=24;
    feedback[0].error=1;fresh[0]=true;
    bool rejected=false;
    try{check(feedback,c,1,false,&fresh);}catch(const SafetyFault&){rejected=true;}
    require(rejected,"partial channel failure hid a valid drive fault");
    feedback[0].error=0;
    check(feedback,c,1,false,&fresh); // Other missing axes are not new invalid replies.
    c.jointAngleLimits=true;HomeReturnBounds held(Joints{},c,false);Joints q{};q[0]=4;
    rejected=false;
    try{held.faultHold(q,c,"fault feedback",&fresh);}catch(const SafetyFault&){rejected=true;}
    require(rejected,"fault hold bypassed explicitly enabled angle safety");
    fresh[0]=false;held.faultHold(q,c,"historical feedback",&fresh);
}
}
int main() {
    try{boundedMemoryAndFreeze();headroomAndFault();admittedBoundaries();feedbackReadiness();unlimitedHomeAndStrictGaitBounds();manualReleaseIsolatesEveryAxisAndRelocksCurrentAngle();allJointAnglesUnrestrictedButFinite();releasedAxisBypassesPDWhileSupportFaultPolicyStaysStrict();antiFoldPreloadBoundaries();recoverableFaultFreezesWithoutRebasingOrClearingRelease();freshSafetyFeedbackSurvivesPartialChannelFailure();}
    catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}
    return 0;
}
