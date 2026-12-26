#include "study_plan.hpp"
#include <iostream>
#include <functional>
using namespace angle_v18;
void rejects(std::function<void()> fn){bool failed=false;try{fn();}catch(const std::exception&){failed=true;}require(failed,"Invalid input must reject");}
int main(){try{
 Limits l;for(int k=0;k<16;++k){l.minimum[k]=rad(k%4==1?-70:-90);l.maximum[k]=-l.minimum[k];}l.velocity.fill(rad(30));l.acceleration.fill(rad(50));
 auto first=read_table(std::filesystem::path(TABLE_ROOT)/"S3/startup_cycle.csv"),steady=read_table(std::filesystem::path(TABLE_ROOT)/"S3/steady_cycle.csv");
 StudyPlan p(first,steady,8,l,candidate("V23_80"),false,.85,1);require(p.total()==67,"Eight cycles plus static must total 67s");
 double v=0,a=0,j=0;bool old_v=false,old_a=false;
 for(const auto& c:p.channels){int k=c.axis;v=std::max(v,c.curve.peak_velocity()[k]/rad(1));a=std::max(a,c.curve.peak_acceleration()[k]/rad(1));j=std::max(j,c.curve.peak_jerk()[k]/rad(1));old_v|=c.curve.peak_velocity()[k]>rad(30);old_a|=c.curve.peak_acceleration()[k]>rad(50);
  require(c.end<=p.cycles[c.cycle-1].begin+(c.half+1)*4+1e-12,"Channel crosses half boundary");
  for(double t:{c.begin,c.end}){auto left=p.sample_side(t,true),right=p.sample_side(t,false);require(left.q==right.q&&left.dq==right.dq&&left.ddq==right.ddq,"C2 channel boundary");}
  for(int n=0;n<=1000;++n){auto r=c.curve.sample(c.duration*n/1000.);auto jerk=c.curve.jerk(c.duration*n/1000.);require(std::abs(r.dq[k])<=c.curve.peak_velocity()[k]+1e-12&&std::abs(r.ddq[k])<=c.curve.peak_acceleration()[k]+1e-12&&std::abs(jerk[k])<=c.curve.peak_jerk()[k]+1e-12,"Derivative root extrema enclosed by Bernstein");}
 }
 require(old_v&&old_a,"Historical software gates must be audit-only");
 ReferenceTimeGuard guard;for(int tick=0;tick<=67000;++tick){double t=tick*.001;guard.check(t);auto r=p.sample(t);for(int k=0;k<16;++k){require(std::isfinite(r.q[k])&&std::isfinite(r.dq[k])&&std::isfinite(r.ddq[k]),"Finite reference");require(r.q[k]>=l.minimum[k]&&r.q[k]<=l.maximum[k],"XML position limit");}}
 rejects([&]{guard.check(66.999);});rejects([&]{p.sample(-1);});rejects([&]{p.sample(std::numeric_limits<double>::quiet_NaN());});
 for(auto cy:p.cycles)for(double t:{cy.begin,cy.end,cy.begin+4}){auto left=p.sample_side(t,true),right=p.sample_side(t,false);require(left.q==right.q&&left.dq==right.dq&&left.ddq==right.ddq,"C2 cycle and half boundary");}
 for(const auto& c:p.channels)if(c.kind=="ADVANCE_AND_SUPPORT"&&c.cycle==2){double expected=c.axis%4==0?23:19.55;require(std::abs(std::abs(c.goal-c.start)-rad(expected))<1e-14,"V2.0 excursion preserved");}
 Joints zero{},goal{};goal[0]=rad(23);auto metadata=l;metadata.velocity.fill(rad(1));metadata.acceleration.fill(rad(1));CoordinatedCurve accepted(zero,goal,metadata,v2_design::travel,true);
 require(std::abs(accepted.extrema().pv.magnitude-1.87733864760991)<1e-12&&std::abs(accepted.extrema().pa.magnitude-5.95212517685016)<1e-12&&accepted.extrema().pj.magnitude==66,"Known degree-six extrema");
 rejects([&]{auto q=goal;q[0]=rad(91);CoordinatedCurve no(zero,q,l,1,true);});rejects([&]{auto q=goal;q[3]=std::numeric_limits<double>::infinity();CoordinatedCurve no(zero,q,l,1,true);});rejects([&]{CoordinatedCurve no(zero,goal,l,0,true);});
 std::cout<<"PASS: 16 axes, 67001 raw reference times, C2 at all channels/halves/eight cycles, XML limits, original 20/35/17/35 amplitudes, archived limits disabled, invalid input and time reversal rejection\n"<<"conservative maxima v="<<v<<" deg/s a="<<a<<" deg/s2 j="<<j<<" deg/s3; period=8s total=67s\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
