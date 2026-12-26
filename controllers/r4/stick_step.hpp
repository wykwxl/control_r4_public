#pragma once
#include <future>
#include <sys/stat.h>
#include <unistd.h>
#include "../../embedded_sim/r5/free_planner/src/pair_v3.hpp"

namespace r4 {
// Local, one-shot spool. The HTTP protocol never accepts paths, joint arrays,
// gains or support masks. Only the private planner and servo may use this file.
struct StickStep {
    std::vector<Reference> rows;
    pairv3::Pose next=pairv3::Home;
};
inline bool stickProfile(const std::string& p) {
    return p=="pair-v3"||p=="v4-15-standard"||p=="v4-15-optimized"||
           p=="v4-30-standard"||p=="v4-30-optimized";
}
inline bool stickTicket(const std::string& s) {
    return s.size()==32 && s.find_first_not_of("0123456789abcdef")==s.npos;
}
inline StickStep readStickStep(const Config& c,const Joints& start,const std::string& profile,
        unsigned long long gate,char key,const std::string& ticket,pairv3::Pose pose) {
    auto need=[](bool ok,const char* why){if(!ok)throw std::runtime_error(why);};
    need(stickTicket(ticket)&&stickProfile(profile),"stick identity");
    const auto uid=::geteuid();
    const std::string dir=uid?"/tmp/im6014-combined-"+std::to_string(uid):"/run/im6014-combined";
    const auto file=dir+"/stick-"+ticket;
    struct stat st{};
    need(!::lstat(dir.c_str(),&st)&&S_ISDIR(st.st_mode)&&st.st_uid==uid&&!(st.st_mode&077)&&
         !::lstat(file.c_str(),&st)&&S_ISREG(st.st_mode)&&st.st_uid==uid&&!(st.st_mode&077)&&
         st.st_nlink==1&&st.st_size<2000000,"stick spool permissions");
    std::ifstream in(file);
    std::string magic,model,name,action;
    unsigned long long step=0;
    int count=0;
    need(bool(in>>magic>>model>>name>>step>>action>>count)&&magic=="STICK1"&&model==R4_MODEL_SHA&&
         name==profile&&step==gate&&action==std::string(1,key)&&count>=3&&count<=1500&&
         (gate?std::string("wsad").find(key)!=std::string::npos:key=='-'),"stick header");
    const bool pair=profile=="pair-v3";
    StickStep plan;
    std::unique_ptr<PairBank> bank;
    const PairBank::Branch* branch=nullptr;
    if(pair&&gate) {
        bank=std::make_unique<PairBank>(c);
        branch=bank->find(pose,static_cast<char>(key-'a'+'A'));
        need(branch&&count==int(branch->rows.size()),"pair branch");
        plan.next=branch->move.to;
    }
    Joints prev=start;
    int leg=-1;
    bool landed=false;
    const double cap=(pair?100.:90.)*deg;
    for(int i=0;i<count;++i) {
        Reference r;
        in>>r.swing;
        for(double& v:r.load) in>>v;
        for(double& v:r.q) in>>v;
        for(double& v:r.dq) in>>v;
        need(bool(in),"truncated stick step");
        if(branch) {
            const auto& expected=branch->rows[i];
            need(r.q==expected.q&&r.dq==expected.dq&&r.load==expected.load&&
                 r.swing==expected.swing,"wrong pair trajectory");
            r=expected;
        } else {
            need(r.swing>=-1&&r.swing<4,"stick leg");
            if(r.swing>=0) {
                need(gate&&!landed&&(leg<0||leg==r.swing),"multiple stick swings");
                leg=r.swing;
            } else if(leg>=0) landed=true;
            for(int l=0;l<4;++l)need(r.load[l]==(l==r.swing?0.:1.),"stick support");
            r.phase=!gate?"STICK_INIT":landed?"STICK_LAND":leg<0?"STICK_SHIFT":"STICK_SWING";
        }
        if(!gate&&!i&&!pair) {
            // The V4 virtual plant starts in low stance, while verified
            // physical HOME is zero. Bridge once under all-support gains.
            need(maxError(start,Joints{})<1e-8&&largestSpeed(r.dq)<1e-8,"HOME seam");
            for(int n=0;n<=300;++n){
                Reference bridge;bridge.phase="STICK_BRIDGE";bridge.t=n*.01;
                for(int j=0;j<16;++j){
                    need(std::isfinite(r.q[j])&&std::abs(r.q[j])<=15*deg,"low stance");
                    bridge.q[j]=smooth(n/300.)*r.q[j];
                    bridge.dq[j]=(bridge.q[j]-prev[j])/.01;
                    need(std::abs(bridge.dq[j])<cap,"bridge speed");
                }
                bounds(bridge.q,c,"stick HOME bridge");
                prev=bridge.q;plan.rows.push_back(bridge);
            }
        }
        for(int j=0;j<16;++j) {
            need(std::isfinite(r.q[j])&&std::isfinite(r.dq[j])&&
                 std::abs(r.q[j])<=(j%4==1?70.:90.)*deg+1e-9&&
                 std::abs(r.dq[j])<=cap+1e-7&&std::abs(r.q[j]-prev[j])<=.01*cap+1e-7,
                 "stick angle/speed/seam");
            if(!gate)need(std::abs(r.q[j])<=15*deg,"stick startup range");
            if(i==0&&!gate&&pair)need(std::abs(r.q[j])<1e-8&&std::abs(r.dq[j])<1e-8,"stick startup zero");
            if(!pair)need(std::abs((r.q[j]-prev[j])/.01-r.dq[j])<1e-5,"stick velocity mismatch");
        }
        bounds(r.q,c,"stick reference");
        if(i==count-1)need(allSupport(r.load)&&maxError(r.q,prev)<1e-8&&largestSpeed(r.dq)<1e-8,"moving boundary");
        prev=r.q;r.t=plan.rows.size()*.01;
        plan.rows.push_back(std::move(r));
    }
    in>>std::ws;
    need(in.eof()&&(!gate||pair||landed),"incomplete stick step");
    return plan;
}

// Same bias relief as SimulationServo, applied before Servo's torque checks.
// Never change the feedback validity supplied to safety or support checks.
struct StickBias {
    Joints relief{},memory{};
    Loads from{{1,1,1,1}},to{{1,1,1,1}};
    double changed=0;
    bool restored() const {
        return std::all_of(relief.begin(),relief.end(),[](double v){return std::abs(v)<1e-12;});
    }
    void apply(Reference& r,JointMask& learn,const Servo& servo,const Config& c,const Joints& q,
               bool pair,bool dwell,bool frozen,double time,double dt) {
        if(to!=r.load){from=servo.load;to=r.load;changed=time;}
        const double w=smooth((time-changed)/c.blend);
        for(int j=0;j<16;++j) {
            if(j%4!=1&&(pair||j%4!=0))continue;
            const int l=j/4;
            const bool restoring=std::abs(relief[j])>1e-12;
            if(restoring||(pair&&dwell))learn[j]=false;
            const double e=r.q[j]-q[j];
            const bool oppose=r.swing==l&&r.load[l]<.999&&
                ((memory[j]*e<0&&std::abs(e)>c.deadband)||(j%4==0&&restoring));
            const double goal=oppose?.9*(1.-(from[l]+w*(to[l]-from[l])))*memory[j]:0.;
            if(!frozen)relief[j]+=std::clamp(goal-relief[j],-3.*dt,3.*dt);
            r.tau[j]-=relief[j];
        }
    }
    void observe(Servo& servo) {
        memory=servo.bias;
        for(int j=0;j<16;++j)servo.bias[j]-=relief[j];
    }
};
} // namespace r4
