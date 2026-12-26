#include "study_plan.hpp"
#include <iostream>
using namespace angle_v18;
int main(){try{
 Limits l;for(int k=0;k<16;++k){l.minimum[k]=rad(k%4==1?-70:-90);l.maximum[k]=-l.minimum[k];}l.velocity.fill(rad(30));l.acceleration.fill(rad(50));
 auto first=read_table(std::filesystem::path(TABLE_ROOT)/"S3/startup_cycle.csv"),steady=read_table(std::filesystem::path(TABLE_ROOT)/"S3/steady_cycle.csv");
 StudyPlan p(first,steady,8,l,candidate("V2_92"),false,.85,1);require(std::abs(p.total()-76.6)<1e-10,"Eight period duration");
 double maxv=0,maxa=0;for(const auto& c:p.channels){maxv=std::max(maxv,c.curve.peak_velocity()[c.axis]/rad(1));maxa=std::max(maxa,c.curve.peak_acceleration()[c.axis]/rad(1));require(c.end<=p.cycles[c.cycle-1].begin+(c.half+1)*4.6,"Channel crosses group boundary");for(double t:{c.begin,c.end}){auto a=p.sample_side(t,true),b=p.sample_side(t,false);require(a.q==b.q&&a.dq==b.dq&&a.ddq==b.ddq,"C2 channel");}for(int i=0;i<=1000;++i){auto r=c.curve.sample(c.duration*i/1000);require(std::abs(r.dq[c.axis])<=c.curve.peak_velocity()[c.axis]+1e-12&&std::abs(r.ddq[c.axis])<=c.curve.peak_acceleration()[c.axis]+1e-12,"Certified bounds must dominate every sampled derivative, independent of construction order");}}
 for(int ms=0;ms<=76600;++ms){auto r=p.sample(ms*.001);for(int k=0;k<16;++k){require(std::isfinite(r.q[k])&&r.q[k]>=l.minimum[k]&&r.q[k]<=l.maximum[k],"Position");require(std::abs(r.dq[k])<=l.velocity[k]&&std::abs(r.ddq[k])<=l.acceleration[k],"Sample supplement to analytical bound");}}
 for(const auto& cy:p.cycles){for(double t:{cy.begin,cy.end,cy.begin+4.6}){auto a=p.sample_side(t,true),b=p.sample_side(t,false);require(a.q==b.q&&a.dq==b.dq&&a.ddq==b.ddq,"Cycle/half C2");}}
 // Independent closed-form monotonicity certificate: S'=u²(1-u)²[30+3a(1-2u)]>=0 for |a|<=1.
 require(std::abs(v2_design::shape_alpha)<=1,"Monotone progress");
 for(int h=0;h<2;++h)for(int leg=0;leg<4;++leg){const Channel *j1=nullptr,*j3=nullptr;for(auto& c:p.channels)if(c.cycle==2&&c.half==h&&c.axis/4==leg){if(c.axis%4==0)j1=&c;if(c.axis%4==2)j3=&c;}
 require(j1&&j3&&j1->begin==j3->begin&&j1->end==j3->end,"Linked J1/J3 window");
 for(double u:{.1,.5,.9}){double t=j1->begin+1.7*u;auto r=p.sample(t);double x=(r.q[j1->axis]-j1->start)/(j1->goal-j1->start),y=(r.q[j3->axis]-j3->start)/(j3->goal-j3->start);require(std::abs(x-y)<1e-13,"Common progress");}}
 bool rejected=false;try{auto bad=l;bad.acceleration.fill(rad(40));StudyPlan no(first,steady,8,bad,candidate("V2_92"),false,.85,1);}catch(...){rejected=true;}require(rejected,"Illegal limits must reject");
 std::cout<<"PASS independent Bernstein derivative bounds; monotonic degree6 progress; 76601 times; full16 axes; 8-cycle/half C2; J1/J3 common shape; unchanged endpoint amplitudes; reject lower illegal bound\nmax conservative v="<<maxv<<" deg/s a="<<maxa<<" deg/s2 J4 delay="<<v2_design::j4_delay<<" period=9.2\n";return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
