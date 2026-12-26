#include "angle_v1/quintic.hpp"
#include "angle_v1/sha256.hpp"
#include <functional>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>
using namespace angle_v1;
namespace {
int tests=0;
void check(bool okay,const std::string& message){if(!okay)throw std::runtime_error(message);}
void close(double a,double b,double eps=1e-10){check(std::abs(a-b)<=eps,"Numeric mismatch");}
void test(const char* name,const std::function<void()>& body){body();++tests;std::cout<<"PASS "<<name<<'\n';}
void rejects(const std::function<void()>& body){bool rejected=false;try{body();}catch(const std::invalid_argument&){rejected=true;}check(rejected,"Expected input rejection");}
Limits limits(){Limits l;l.minimum.fill(rad(-90));l.maximum.fill(rad(90));l.velocity.fill(rad(10));l.acceleration.fill(rad(20));return l;}
}
int main(){try{
  Joints zero{},goal{};for(std::size_t i=0;i<axes;++i)goal[i]=rad((i%2?-1:1)*(1+static_cast<double>(i)/4));
  const auto l=limits();const Quintic p(zero,goal,l,2,DurationPolicy::Strict);
  test("exact_rest_endpoints_and_hold",[&]{for(double t:{0.0,2.0,10.0}){const auto r=p.sample(t);for(std::size_t i=0;i<axes;++i){close(r.q[i],t==0?0:goal[i],0);close(r.dq[i],0,0);close(r.ddq[i],0,0);}check(r.complete==(t>=2),"Completion flag");}});
  test("all_16_axes_shared_progress",[&]{for(double t:{0.25,0.5,1.0,1.5,1.75}){const auto r=p.sample(t);for(std::size_t i=1;i<axes;++i)close(r.q[i]/goal[i],r.q[0]/goal[0]);}});
  test("monotonic_no_position_overshoot",[&]{Joints previous=zero;for(int n=0;n<=2000;++n){const auto r=p.sample(n*0.001);for(std::size_t i=0;i<axes;++i){check(r.q[i]>=std::min(0.0,goal[i])-1e-14&&r.q[i]<=std::max(0.0,goal[i])+1e-14,"Overshoot");check((r.q[i]-previous[i])*goal[i]>=-1e-14,"Nonmonotonic");}previous=r.q;}});
  test("analytic_velocity_peak",[&]{const auto r=p.sample(1);for(std::size_t i=0;i<axes;++i)close(std::abs(r.dq[i]),p.peak_velocity()[i]);});
  test("analytic_acceleration_extrema",[&]{for(double u:{(3-std::sqrt(3.0))/6,(3+std::sqrt(3.0))/6}){const auto r=p.sample(2*u);for(std::size_t i=0;i<axes;++i)close(std::abs(r.ddq[i]),p.peak_acceleration()[i]);}});
  test("derivatives_match_finite_differences",[&]{const double h=1e-5;for(double t:{0.2,0.7,1.3,1.8}){auto a=p.sample(t-h),b=p.sample(t),c=p.sample(t+h);for(std::size_t i=0;i<axes;++i){close((c.q[i]-a.q[i])/(2*h),b.dq[i],1e-9);close((c.dq[i]-a.dq[i])/(2*h),b.ddq[i],1e-9);}}});
  test("sampled_derivatives_respect_analytic_limits",[&]{for(int n=0;n<=2000;++n){const auto r=p.sample(n*.001);for(std::size_t i=0;i<axes;++i){check(std::abs(r.dq[i])<=p.peak_velocity()[i]+1e-12,"Velocity peak");check(std::abs(r.ddq[i])<=p.peak_acceleration()[i]+1e-12,"Acceleration peak");}}});
  test("strict_rejects_short_duration",[&]{rejects([&]{Quintic q(zero,goal,l,0.01,DurationPolicy::Strict);});});
  test("stretch_uses_slowest_axis_common_time",[&]{const Quintic s(zero,goal,l,.01,DurationPolicy::Stretch);close(s.duration(),s.required_duration(),0);for(std::size_t i=0;i<axes;++i){check(s.peak_velocity()[i]<=l.velocity[i]*(1+1e-12),"Stretched velocity");check(s.peak_acceleration()[i]<=l.acceleration[i]*(1+1e-12),"Stretched acceleration");}auto r=s.sample(s.duration());for(std::size_t i=0;i<axes;++i)close(r.q[i],goal[i],0);});
  test("stretch_preserves_longer_requested_time",[&]{Quintic s(zero,goal,l,3,DurationPolicy::Stretch);close(s.duration(),3,0);});
  test("zero_displacement_holds_all_axes",[&]{Quintic s(goal,goal,l,2,DurationPolicy::Strict);for(double t:{0.,1.,2.,3.}){auto r=s.sample(t);for(std::size_t i=0;i<axes;++i){close(r.q[i],goal[i],0);close(r.dq[i],0,0);close(r.ddq[i],0,0);}}});
  test("goal_outside_limit_is_not_clipped",[&]{auto bad=goal;bad[15]=rad(91);rejects([&]{Quintic s(zero,bad,l,20,DurationPolicy::Strict);});close(bad[15],rad(91),0);});
  test("start_outside_limit",[&]{auto bad=zero;bad[0]=rad(-91);rejects([&]{Quintic s(bad,goal,l,20,DurationPolicy::Strict);});});
  test("exact_position_limits_allowed",[&]{auto a=zero,b=zero;a[3]=l.minimum[3];b[3]=l.maximum[3];Quintic s(a,b,l,40,DurationPolicy::Strict);close(s.sample(40).q[3],b[3],0);});
  test("invalid_velocity_limits",[&]{for(double v:{0.,-1.}){auto bad=l;bad.velocity[0]=v;rejects([&]{Quintic s(zero,goal,bad,2,DurationPolicy::Strict);});}});
  test("invalid_acceleration_limits",[&]{auto bad=l;bad.acceleration[3]=0;rejects([&]{Quintic s(zero,goal,bad,2,DurationPolicy::Strict);});});
  test("inverted_position_limits",[&]{auto bad=l;bad.minimum[4]=2;bad.maximum[4]=1;rejects([&]{Quintic s(zero,goal,bad,2,DurationPolicy::Strict);});});
  test("nonfinite_inputs_all_fields",[&]{for(double v:{std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity(),-std::numeric_limits<double>::infinity()}){auto bad=goal;bad[8]=v;rejects([&]{Quintic s(zero,bad,l,2,DurationPolicy::Strict);});auto bad_start=zero;bad_start[5]=v;rejects([&]{Quintic s(bad_start,goal,l,2,DurationPolicy::Strict);});for(int field=0;field<4;++field){auto bad_l=l;Joints* fields[]={&bad_l.minimum,&bad_l.maximum,&bad_l.velocity,&bad_l.acceleration};(*fields[field])[7]=v;rejects([&]{Quintic s(zero,goal,bad_l,2,DurationPolicy::Strict);});}}});
  test("invalid_requested_duration",[&]{for(double v:{0.,-1.,std::numeric_limits<double>::infinity(),std::numeric_limits<double>::quiet_NaN()})rejects([&]{Quintic s(zero,goal,l,v,DurationPolicy::Strict);});});
  test("invalid_sample_time",[&]{for(double v:{-1.,std::numeric_limits<double>::infinity(),std::numeric_limits<double>::quiet_NaN()})rejects([&]{p.sample(v);});});
  test("invalid_policy",[&]{rejects([&]{Quintic s(zero,goal,l,2,static_cast<DurationPolicy>(42));});});
  test("invalid_or_exceeded_time_budget",[&]{rejects([&]{Quintic s(zero,goal,l,2,DurationPolicy::Strict,0,60);});rejects([&]{Quintic s(zero,goal,l,61,DurationPolicy::Strict);});rejects([&]{Quintic s(zero,goal,l,.01,DurationPolicy::Stretch,.01,.02);});});
  test("five_degree_two_second_contract",[&]{Joints target{};target[0]=target[1]=rad(5);target[2]=target[3]=rad(-5);Quintic s(zero,target,l,2,DurationPolicy::Strict);close(s.peak_velocity()[0]/rad(1),4.6875);close(s.peak_acceleration()[0]/rad(1),7.216878364870322,1e-10);auto r=s.sample(1);for(std::size_t i=4;i<axes;++i){close(r.q[i],0,0);close(r.dq[i],0,0);close(r.ddq[i],0,0);}});
  test("return_segment_symmetry",[&]{Quintic back(goal,zero,l,2,DurationPolicy::Strict);for(double t:{0.,.2,1.,1.8,2.}){auto a=p.sample(t),b=back.sample(2-t);for(std::size_t i=0;i<axes;++i){close(a.q[i],b.q[i]);close(a.dq[i],-b.dq[i]);close(a.ddq[i],b.ddq[i]);}}});
  test("sha256_known_vectors",[&]{check(sha256({})=="E3B0C44298FC1C149AFBF4C8996FB92427AE41E4649B934CA495991B7852B855","Empty SHA256");check(sha256({'a','b','c'})=="BA7816BF8F01CFEA414140DE5DAE2223B00361A396177A9CB410FF61F20015AD","abc SHA256");std::vector<unsigned char> million(1000000,'a');check(sha256(million)=="CDC76E5C9914FB9281A1C7E284D73E67F1809A48A497200E046D39CCC7112CD0","Long SHA256");});
  std::cout<<"PASS_TOTAL="<<tests<<'\n';return 0;
}catch(const std::exception& e){std::cerr<<"FAIL after "<<tests<<" groups: "<<e.what()<<'\n';return 1;}}
