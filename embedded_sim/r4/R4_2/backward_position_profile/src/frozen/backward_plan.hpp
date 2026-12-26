#pragma once
#include "study_plan.hpp"
// Trajectory-only verbatim prefix of Backward V1. Assertion adapter has no math.
inline void ensure(bool ok,const std::string& why){angle_v18::require(ok,why);}
#pragma once
// Exchange endpoint ROLES on the same FK-checked [-3,40] logical angle interval.
// Keep lift->swing->lower order, channel times, S5/S6, coupling and HOME state.
// This is neither all-axis negation nor time reversal.
struct BackwardPlan:StudyPlan {
 BackwardPlan(const std::vector<angle_v18::Target>&startup,const std::vector<angle_v18::Target>&steady,int count,const angle_v1::Limits&limits,const angle_v18::Candidate&p,bool first_only=false,double a3=.9,double a4=1)
 :StudyPlan(startup,steady,count,limits,p,first_only,a3,a4){
  angle_v1::Joints previous{};
  for(auto&ch:channels)if(ch.axis%4==0||ch.axis%4==2){
   ensure(ch.kind=="ADVANCE_AND_SUPPORT","UNEXPECTED_HORIZONTAL_CHANNEL");
   const int leg=ch.axis/4;const double side=(leg==0||leg==2)?1:-1;
   const bool swing=(leg==0||leg==3)==(ch.half==0);
   const double logical_goal=swing?-3.:40.;
   const double goal=angle_v1::rad((ch.axis%4==0?-side:.9*side)*logical_goal);
   ch=angle_v18::Channel(ch.axis,ch.cycle,ch.half,ch.kind,ch.begin,ch.duration,previous[ch.axis],goal,limits);
   previous[ch.axis]=goal;
  }
  for(auto&s:segments){s.start=sample_side(s.begin,false).q;s.target.q=sample_side(s.end,true).q;}
  for(auto&cy:cycles){cy.start_ref=sample_side(cy.begin,false).q;cy.end_ref=sample_side(cy.end,true).q;}
  for(std::size_t i=1;i<cycles.size();++i)ensure(cycles[i].start_ref==cycles[i-1].end_ref&&cycles[i].start_ref==cycles[i].end_ref,"BACKWARD_ORBIT_NOT_CLOSED");
 }
};

