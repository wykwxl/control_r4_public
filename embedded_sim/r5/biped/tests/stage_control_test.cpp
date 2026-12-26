// 功能与用途：自动化回归：检查R5双足的分段轨迹合法性、一次性继续令牌和停稳门，用于板端或隔离测试环境中的功能验证。
// Board-side pure contracts; no serial, suction or simulation process.
#include "r5_biped_stages.hpp"
#include <iostream>
using namespace r4;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
template<class F>void rejects(F action){bool rejected=false;try{action();}catch(const std::runtime_error&){rejected=true;}require(rejected,"invalid biped reference accepted");}
std::vector<Reference> fixture(int cycles) {
    std::vector<Reference> refs(300+700*cycles);
    for(std::size_t i=0;i<refs.size();++i) {
        auto& r=refs[i];r.t=i*.01;
        if(i<300){r.phase="R5_BIPED_HOME_REFERENCE";continue;}
        const auto local=(i-300)%350;const bool a=((i-300)/350)%2==0;
        const char* phasesA[]={"R5_BIPED_A_LIFT","R5_BIPED_A_ADVANCE_AND_B_SUPPORT_PUSH","R5_BIPED_A_LOWER","R5_BIPED_A_CONTACT_HOLD"};
        const char* phasesB[]={"R5_BIPED_B_LIFT","R5_BIPED_B_ADVANCE_AND_A_SUPPORT_PUSH","R5_BIPED_B_LOWER","R5_BIPED_FINAL_HOLD"};
        const int phase=local<103?0:local<168?1:local<335?2:3;r.phase=(a?phasesA:phasesB)[phase];
        if(local<335)r.load=a?Loads{{0,1,1,0}}:Loads{{1,0,0,1}};
    }
    return refs;
}
void plans() {
    Config c;
    for(int cycles:{2,4,8}) {
        const auto refs=fixture(cycles);const auto plan=r5BipedStagePlan(refs,c,cycles);
        std::vector<std::size_t> indices;
        for(std::size_t i=0;i<plan.after.size();++i)if(plan.after[i]!=StageGate::None)indices.push_back(i);
        require(indices.size()==static_cast<std::size_t>(2*cycles+1),"wrong pair gate count");
        require(indices[0]==299&&indices[1]==649&&indices[2]==999,"source boundary off by one");
        require(plan.after[299]==StageGate::BipedReady&&plan.after[649]==StageGate::BipedLanded&&plan.after.back()==StageGate::Complete,"incorrect pair gates");
        require(r5BipedCompletedGroups(refs.size()-1)==2*cycles,"final source frame not counted");
        require(hasStageMarkers(refs),"pair references could bypass explicit stage protocol");
    }
    auto bad=fixture(2);bad[300].load={{0,1,1,1}};rejects([&]{r5BipedStagePlan(bad,c,2);});
    bad=fixture(2);bad[650].phase="R5_BIPED_A_LIFT";rejects([&]{r5BipedStagePlan(bad,c,2);});
    bad=fixture(2);bad[50].t+=.01;rejects([&]{r5BipedStagePlan(bad,c,2);});
    bad=fixture(2);bad[400].q[3]=.01;rejects([&]{r5BipedStagePlan(bad,c,2);});
    bad=fixture(2);bad[400].q[0]=.01;rejects([&]{r5BipedStagePlan(bad,c,2);});
    bad=fixture(2);bad[400].tau[2]=.1;rejects([&]{r5BipedStagePlan(bad,c,2);});
    bad=fixture(2);bad[400].q[1]=std::numeric_limits<double>::quiet_NaN();rejects([&]{r5BipedStagePlan(bad,c,2);});
    bad=fixture(2);bad[649].dq[1]=.01;rejects([&]{r5BipedStagePlan(bad,c,2);});
    bad=fixture(2);bad[650].q[1]=.004;rejects([&]{r5BipedStagePlan(bad,c,2);});
    bad=fixture(2);bad[650].dq[1]=.03;rejects([&]{r5BipedStagePlan(bad,c,2);});
    bad=fixture(2);bad.pop_back();rejects([&]{r5BipedStagePlan(bad,c,2);});
    bad=fixture(2);rejects([&]{r5BipedStagePlan(bad,c,4);});
    c.supportGate=false;rejects([&]{r5BipedStagePlan(bad,c,2);});
}
void g2Plans() {
    constexpr auto timing=R5BipedTiming::G2;
    Config c;
    for(int cycles:{2,4,8}) {
        std::vector<Reference> refs(300+900*cycles);
        for(std::size_t i=0;i<refs.size();++i) {
            auto& r=refs[i];
            r.t=i*.01;
            r.phase=r5BipedPhase(i,timing);
            r.load=r5BipedSupport(i,timing);
            if(i<300)continue;
            const auto half=(i-300)/450,local=(i-300)%450;
            if(local==0)r.q=refs[i-1].q;
            for(int leg=0;leg<4;++leg) {
                const auto j4=r5BipedG2J4Reference(half,local,leg);
                r.q[leg*4+3]=j4.q;
                r.dq[leg*4+3]=j4.dq;
                const bool swing=(leg==0||leg==3)==(half%2==0);
                if(local>=430) {
                    r.q[leg*4]=(leg%2?1:-1)*(swing?25:-3)*deg;
                    r.q[leg*4+2]=-.9*r.q[leg*4];
                }
                if(swing&&local>=200&&local<250)r.q[leg*4+1]=(leg%2?-60:60)*deg;
            }
        }
        const auto plan=r5BipedStagePlan(refs,c,cycles,timing);
        for(int group=1;group<2*cycles;++group)
            require(plan.after[299+450*group]==StageGate::BipedLanded,"G2 pair gate miscounted");
        require(plan.after[299]==StageGate::BipedReady&&plan.after[649]==StageGate::None&&
                plan.after.back()==StageGate::Complete,"G2 must use its own full boundaries");
        require(r5BipedCompletedGroups(refs.size()-1,timing)==2*cycles&&r5BipedGroup(750,timing)==1,
                "G2 active/completed group is incorrect");
        require(refs[601].q[3]==-6.5*deg&&refs[1048].q[7]==8.*deg&&
                refs[1049].q[11]==-7.5*deg&&refs[600].q[15]==3.*deg,
                "G2 J4 peak positions or group timing changed");
        require(refs[749].q[3]==-3.6*deg&&refs[1199].q[7]==4.*deg&&
                refs[1199].q[11]==-4.*deg&&refs[1199].q[15]==1.5*deg&&
                refs[1436].q[3]==refs[1199].q[3],
                "G2 J4 must hold through support and start the next swing from that angle");
        rejects([&]{r5BipedStagePlan(refs,c,cycles);});
        refs[601].q[3]=0.;
        rejects([&]{r5BipedStagePlan(refs,c,cycles,timing);});
        refs[601].q[3]=-6.5*deg;
        const double swingSpeed=refs[1016].dq[7];
        require(swingSpeed>0.,"G2 J8 velocity missing during swing");
        refs[1016].dq[7]=0.;
        rejects([&]{r5BipedStagePlan(refs,c,cycles,timing);});
        refs[1016].dq[7]=swingSpeed;
        refs[500].q[1]=0;
        rejects([&]{r5BipedStagePlan(refs,c,cycles,timing);});
    }
    require(r5BipedPhase(500,timing)=="R5_BIPED_G2_A_PEAK_HOLD_ADVANCE"&&
            r5BipedPhase(749,timing)=="R5_BIPED_G2_A_CONTACT_HOLD","G2 phase mismatch");
}
void ownership() {
    R5StageRun run;run.arm(true);const auto first=run.run;run.enter(StageGate::BipedReady);
    require(!run.accept(first,run.gate,true),"single-leg command continued pair motion");
    require(!run.accept(first,run.gate,false,true),"unready pair continued");
    require(!run.accept(first+1,run.gate,true,true),"wrong pair run continued");
    const auto gate=run.gate;
    require(run.accept(first,gate,true,true),"ready pair rejected");
    require(!run.accept(first,gate,true,true),"duplicate pair continuation accepted");
    run.enter(StageGate::BipedLanded);require(!run.accept(first,gate,true,true),"old group gate accepted");
    run.cancel();require(!run.accept(first,run.gate,true,true),"cancelled pair continued");
    run.clear();run.arm();run.enter(StageGate::Ready);
    require(!run.biped&&!run.accept(run.run,run.gate,true,true),"pair command continued single-leg motion");
    require(run.accept(run.run,run.gate,true),"existing single-leg continuation regressed");
}
}
int main(){try{plans();g2Plans();ownership();std::cout<<"PASS independent R5 biped stage contracts\n";return 0;}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
