#pragma once
#include "angle_v1/quintic.hpp"
#include "v2_design.hpp"
#include <vector>
#include <limits>
namespace angle_v18 {
// Independent extrema calculation from derivative polynomial roots on [0,1].
// Recursive derivative root isolation partitions each polynomial into monotone
// intervals; bisection refines its real roots. Endpoints and repeated roots are included.
using Polynomial=std::vector<long double>;
inline long double evaluate(const Polynomial& p,long double u){long double v=0;for(auto i=p.rbegin();i!=p.rend();++i)v=v*u+*i;return v;}
inline Polynomial derivative(const Polynomial& p){Polynomial d;for(std::size_t i=1;i<p.size();++i)d.push_back(i*p[i]);return d.empty()?Polynomial{0}:d;}
inline std::vector<long double> roots01(Polynomial p){
 while(p.size()>1&&p.back()==0)p.pop_back();
 if(p.size()<2)return {};
 if(p.size()==2){const auto u=-p[0]/p[1];return u>=0&&u<=1?std::vector<long double>{u}:std::vector<long double>{};}
 auto knots=roots01(derivative(p));knots.push_back(0);knots.push_back(1);std::sort(knots.begin(),knots.end());
 knots.erase(std::unique(knots.begin(),knots.end(),[](auto a,auto b){return std::abs(a-b)<1e-17L;}),knots.end());
 std::vector<long double> result;
 for(auto u:knots)if(std::abs(evaluate(p,u))<1e-15L)result.push_back(u);
 for(std::size_t i=1;i<knots.size();++i){auto a=knots[i-1],b=knots[i],fa=evaluate(p,a),fb=evaluate(p,b);if(fa*fb>=0)continue;
   for(int n=0;n<100;++n){auto mid=(a+b)/2,fm=evaluate(p,mid);if(fa*fm<=0){b=mid;fb=fm;}else{a=mid;fa=fm;}}result.push_back((a+b)/2);}
 std::sort(result.begin(),result.end());result.erase(std::unique(result.begin(),result.end(),[](auto a,auto b){return std::abs(a-b)<1e-14L;}),result.end());return result;
}
struct Extremum {double magnitude=0,u=0,signed_value=0;};
inline Extremum polynomial_peak(const Polynomial& p){
 auto points=roots01(derivative(p));points.push_back(0);points.push_back(1);std::sort(points.begin(),points.end());Extremum peak;
 for(auto u:points){auto v=evaluate(p,u);if(std::abs(v)>peak.magnitude){peak={double(std::abs(v)),double(u),double(v)};}}return peak;
}
inline double choose(int n,int k){double v=1;for(int i=1;i<=k;++i)v=v*(n-i+1)/i;return v;}
inline double bernstein_bound(const std::vector<double>& b,int depth){
 if(depth==0){double v=0;for(auto a:b)v=std::max(v,std::abs(a));return v;}
 std::vector<double> row=b,left{b.front()},right{b.back()};
 for(std::size_t n=b.size()-1;n;--n){for(std::size_t j=0;j<n;++j)row[j]=(row[j]+row[j+1])*.5;left.push_back(row.front());right.push_back(row[n-1]);}
 std::reverse(right.begin(),right.end());return std::max(bernstein_bound(left,depth-1),bernstein_bound(right,depth-1));
}
inline double polynomial_bound(const Polynomial& power){
 int n=int(power.size())-1;std::vector<double> b(n+1);double magnitude=0;
 for(int k=0;k<=n;++k)for(int i=0;i<=k;++i)b[k]+=double(power[i])*choose(k,i)/choose(n,i);
 for(auto p:power)magnitude+=double(std::abs(p));
 return std::nextafter(bernstein_bound(b,10)+1e-10*(1+magnitude),std::numeric_limits<double>::infinity());
}
struct ProgressExtrema {
 Polynomial v,a,j;Extremum pv,pa,pj;double bv,ba,bj;
 explicit ProgressExtrema(bool shaped):v(shaped?Polynomial{0,0,33,-72,45,-6}:Polynomial{0,0,30,-60,30}),a(derivative(v)),j(derivative(a)),pv(polynomial_peak(v)),pa(polynomial_peak(a)),pj(polynomial_peak(j)),bv(polynomial_bound(v)),ba(polynomial_bound(a)),bj(polynomial_bound(j)){
  if(pv.magnitude>bv||pa.magnitude>ba||pj.magnitude>bj)throw std::runtime_error("Extrema/Bernstein cross-check failed");
 }
};
class CoordinatedCurve {
 angle_v1::Joints start_,goal_,delta_,vp_{},ap_{},jp_{};double T_,alpha_;const ProgressExtrema* extrema_;
 public:
 CoordinatedCurve(const angle_v1::Joints& start,const angle_v1::Joints& goal,const angle_v1::Limits& lim,double T,bool shaped)
 :start_(start),goal_(goal),T_(T),alpha_(shaped?v2_design::shape_alpha:0){
  static_assert(!v2_design::historical_planning_limits_enabled,"V23 historical reference gates must be explicitly disabled");
  if(!std::isfinite(T)||T<=0)throw std::invalid_argument("INVALID_DURATION");
  if(!(std::isfinite(alpha_)&&alpha_>=0&&alpha_<=1))throw std::invalid_argument("Unapproved progress shape");
  static const ProgressExtrema six(true),five(false);extrema_=shaped?&six:&five;
  for(int k=0;k<16;++k){
   if(!std::isfinite(start[k])||!std::isfinite(goal[k])||!std::isfinite(lim.minimum[k])||!std::isfinite(lim.maximum[k])||!std::isfinite(lim.velocity[k])||!std::isfinite(lim.acceleration[k]))throw std::invalid_argument("NONFINITE");
   if(lim.minimum[k]>lim.maximum[k]||lim.velocity[k]<=0||lim.acceleration[k]<=0)throw std::invalid_argument("INVALID_LIMIT_METADATA");
   if(start[k]<lim.minimum[k]||start[k]>lim.maximum[k]||goal[k]<lim.minimum[k]||goal[k]>lim.maximum[k])throw std::invalid_argument("POSITION_LIMIT");
   // S' is nonnegative, so all intermediate positions are between endpoints.
   delta_[k]=goal[k]-start[k];vp_[k]=extrema_->bv*std::abs(delta_[k])/T;ap_[k]=extrema_->ba*std::abs(delta_[k])/T/T;jp_[k]=extrema_->bj*std::abs(delta_[k])/T/T/T;
   if(!std::isfinite(delta_[k])||!std::isfinite(vp_[k])||!std::isfinite(ap_[k])||!std::isfinite(jp_[k]))throw std::invalid_argument("NONFINITE_DERIVATIVE");
   // No comparison with archived 30deg/s or 50deg/s². Physical protections stay in dynamics.cpp.
  }
 }
 angle_v1::Reference sample(double elapsed)const{
  if(!std::isfinite(elapsed)||elapsed<0)throw std::invalid_argument("INVALID_SAMPLE_TIME");angle_v1::Reference r;r.complete=elapsed>=T_;
  if(elapsed==0||r.complete){r.q=r.complete?goal_:start_;return r;}
  double u=elapsed/T_,w=1-u,a=alpha_,s=u*u*u*(10+u*(-15+6*u))+a*u*u*u*w*w*w;
  double ds=u*u*w*w*(30+3*a*(1-2*u))/T_,dds=6*u*w*(10*(1-2*u)+a*(1-5*u+5*u*u))/T_/T_;
  for(int k=0;k<16;++k){r.q[k]=start_[k]+delta_[k]*s;r.dq[k]=delta_[k]*ds;r.ddq[k]=delta_[k]*dds;if(!std::isfinite(r.q[k])||!std::isfinite(r.dq[k])||!std::isfinite(r.ddq[k]))throw std::runtime_error("NONFINITE_SAMPLE");}return r;
 }
 angle_v1::Joints jerk(double elapsed)const{
  if(!std::isfinite(elapsed)||elapsed<0)throw std::invalid_argument("INVALID_SAMPLE_TIME");angle_v1::Joints out{};
  if(elapsed>T_)return out;const double j=double(evaluate(extrema_->j,elapsed/T_))/T_/T_/T_;for(int k=0;k<16;++k)out[k]=delta_[k]*j;return out;
 }
 // Endpoints use one-sided in-channel jerk. C2 is required; C3 is not claimed.
 const ProgressExtrema& extrema()const{return *extrema_;}
 const angle_v1::Joints& peak_velocity()const{return vp_;}
 const angle_v1::Joints& peak_acceleration()const{return ap_;}
 const angle_v1::Joints& peak_jerk()const{return jp_;}
};
}
