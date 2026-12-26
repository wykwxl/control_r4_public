#pragma once
#include "angle_v1/quintic.hpp"
#include "v2_design.hpp"
#include <vector>
#include <limits>
namespace angle_v18 {
// Polynomial bounds use the Bernstein convex-hull property on subdivided intervals.
// No dense sample is used as the constraint certificate.
inline double choose(int n,int k){double v=1;for(int i=1;i<=k;++i)v=v*(n-i+1)/i;return v;}
inline double bernstein_bound(const std::vector<double>& b,int depth){
 if(depth==0){double v=0;for(auto a:b)v=std::max(v,std::abs(a));return v;}
 std::vector<double> row=b,left{b.front()},right{b.back()};
 for(std::size_t n=b.size()-1;n;--n){for(std::size_t j=0;j<n;++j)row[j]=(row[j]+row[j+1])*.5;left.push_back(row.front());right.push_back(row[n-1]);}
 std::reverse(right.begin(),right.end());return std::max(bernstein_bound(left,depth-1),bernstein_bound(right,depth-1));
}
inline double polynomial_bound(const std::vector<double>& power){
 int n=int(power.size())-1;std::vector<double> b(n+1);double magnitude=0;
 for(int k=0;k<=n;++k)for(int i=0;i<=k;++i)b[k]+=power[i]*choose(k,i)/choose(n,i);
 for(auto p:power)magnitude+=std::abs(p);
 // Error cushion dominates all double rounding in conversion and ten de Casteljau levels.
 return std::nextafter(bernstein_bound(b,10)+1e-10*(1+magnitude),std::numeric_limits<double>::infinity());
}
class CoordinatedCurve {
 angle_v1::Joints start_,goal_,delta_,vp_{},ap_{};double T_,alpha_;
 public:
 CoordinatedCurve(const angle_v1::Joints& start,const angle_v1::Joints& goal,const angle_v1::Limits& lim,double T,bool shaped)
 :start_(start),goal_(goal),T_(T),alpha_(shaped?v2_design::shape_alpha:0){
  angle_v1::Quintic strict(start,goal,lim,T,angle_v1::DurationPolicy::Strict);
  if(!(std::isfinite(alpha_)&&std::abs(alpha_)<=1))throw std::invalid_argument("Unapproved progress shape");
  constexpr double a=v2_design::shape_alpha;static const double shaped_v=polynomial_bound({0,0,30+3*a,-60-12*a,30+15*a,-6*a});const double v=shaped?shaped_v:1.875;
  static const double shaped_a=polynomial_bound({0,60+6*a,-180-36*a,120+60*a,-30*a});const double acc=shaped?shaped_a:10*std::sqrt(3.)/3;
  for(int k=0;k<16;++k){delta_[k]=goal[k]-start[k];vp_[k]=v*std::abs(delta_[k])/T;ap_[k]=acc*std::abs(delta_[k])/T/T;if(vp_[k]>lim.velocity[k]||ap_[k]>lim.acceleration[k])throw std::invalid_argument("V2_STRICT_SHAPE_LIMIT");}
 }
 angle_v1::Reference sample(double elapsed)const{
  if(!std::isfinite(elapsed)||elapsed<0)throw std::invalid_argument("Invalid sample");angle_v1::Reference r;r.complete=elapsed>=T_;
  if(elapsed==0||r.complete){r.q=r.complete?goal_:start_;return r;}
  double u=elapsed/T_,w=1-u,a=alpha_,s=u*u*u*(10+u*(-15+6*u))+a*u*u*u*w*w*w;
  double ds=u*u*w*w*(30+3*a*(1-2*u))/T_,dds=6*u*w*(10*(1-2*u)+a*(1-5*u+5*u*u))/T_/T_;
  for(int k=0;k<16;++k){r.q[k]=start_[k]+delta_[k]*s;r.dq[k]=delta_[k]*ds;r.ddq[k]=delta_[k]*dds;}return r;
 }
 const angle_v1::Joints& peak_velocity()const{return vp_;}const angle_v1::Joints& peak_acceleration()const{return ap_;}
};
}
