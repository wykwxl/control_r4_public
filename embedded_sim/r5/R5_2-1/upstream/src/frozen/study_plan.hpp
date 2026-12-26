#pragma once
#include "angle_v18/plan.hpp"

// Local experiment adapter. Original V1.8 source and timing are read unchanged.
// Scale complete joint channels, including support motion and all derivatives.
struct StudyPlan : angle_v18::Plan {
  double alpha3, alpha4;
  static bool allowed(double a) {
    return std::isfinite(a) && (a==.90);
  }
  static double scale_for(int k,double a3,double a4) {
    return k%4==2?a3:k%4==3?a4:1.;
  }
  StudyPlan(const std::vector<angle_v18::Target>& startup,
            const std::vector<angle_v18::Target>& steady,int count,
            const angle_v1::Limits& limits,const angle_v18::Candidate& p,
            bool first_only=false,double a3=1,double a4=1)
    :angle_v18::Plan(startup,steady,count,limits,p,first_only),alpha3(a3),alpha4(a4) {
    angle_v18::require(allowed(a3)&&a4==1,"Explicit study alpha required");
    const auto home=angle_v18::Plan::sample(0).q;
    for(auto& ch:channels) {
      double a=scale_for(ch.axis,a3,a4);
      ch=angle_v18::Channel(ch.axis,ch.cycle,ch.half,ch.kind,ch.begin,ch.duration,
                          ch.axis%4==3?home[ch.axis]:a*ch.start,
                          ch.axis%4==3?home[ch.axis]:a*ch.goal,limits);
    }
    auto scaled=[&](angle_v1::Joints& q){for(int k=0;k<16;++k)q[k]=k%4==3?home[k]:q[k]*scale_for(k,a3,a4);};
    for(auto& s:segments){scaled(s.start);scaled(s.target.q);}
    for(auto& cy:cycles){scaled(cy.start_ref);scaled(cy.end_ref);}
    for(const auto& ch:channels)for(double t:{ch.begin,ch.end}) {
      auto l=sample_side(t,true),r=sample_side(t,false);
      angle_v18::require(l.q==r.q&&l.dq==r.dq&&l.ddq==r.ddq,"Study channel C2 failure");
    }
    for(std::size_t i=1;i<cycles.size();++i)
      angle_v18::require(cycles[i-1].end_ref==cycles[i].start_ref&&
                        cycles[i].start_ref==cycles[i].end_ref,"Study cycle C2 failure");
  }
};
