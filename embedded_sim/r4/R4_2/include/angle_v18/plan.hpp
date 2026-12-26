#pragma once
#include "angle_v1/config.hpp"
#include "coordinated_curve.hpp"
#include <filesystem>
#include <fstream>
#include <sstream>
#include <vector>

namespace angle_v18 {
using namespace angle_v1;
namespace cfg=angle_v1::config;
inline void require(bool ok,const std::string& why){if(!ok)throw std::runtime_error(why);}
// Per independent dynamical run. Pause may repeat time; no cycle reset.
struct ReferenceTimeGuard {double previous=-1;
 void check(double t){if(!std::isfinite(t)||t<0||t<previous)throw std::runtime_error("REFERENCE_TIME_REVERSED_OR_NONFINITE");previous=t;}
};
struct Candidate {std::string id="V23_80";double stance_shift=0;double b=35,t=20,p=3,lift=v2_design::lift,travel=v2_design::travel,lower=v2_design::lower,hold=v2_design::hold,period=v2_design::period;};
inline Candidate candidate(const std::string& id){require(id=="V23_80","Only V23_80");return {};}
struct Target {std::string name;double duration;Joints q;};
inline Joints posture(double at,double ab,double bt,double bb){
 Joints q{};for(int l=0;l<4;++l){const double side=l==0||l==2?1:-1,t=l==0||l==3?at:bt,b=l==0||l==3?ab:bb;
 q[4*l]=rad(-side*t);q[4*l+1]=rad(side*b);q[4*l+2]=rad(side*t);q[4*l+3]=rad(-side*b);}return q;
}
inline std::vector<Target> read_table(const std::filesystem::path& path){
 std::ifstream in(path);require(bool(in),"Missing S3 source angle table");std::string line;std::getline(in,line);if(!line.empty()&&line.back()=='\r')line.pop_back();
 std::string h="phase,duration_s";for(auto* leg:cfg::legs)for(int j=1;j<=4;++j)h+=","+std::string(leg)+"_j"+std::to_string(j)+"_deg";
 require(line==h,"Table name/order mismatch");std::vector<Target> rows;
 while(std::getline(in,line)){if(line.empty())continue;std::replace(line.begin(),line.end(),',',' ');std::istringstream s(line);Target row;
 require(bool(s>>row.name>>row.duration)&&std::isfinite(row.duration)&&row.duration>0,"Invalid source phase");
 for(auto& q:row.q){double d;require(bool(s>>d)&&std::isfinite(d),"Invalid source angle");q=rad(d);}std::string extra;require(!(s>>extra),"Extra source field");rows.push_back(row);}return rows;
}
inline void validate_table(const std::vector<Target>& rows,bool startup){
 const std::array<std::string,8> names={"A_LIFT","A_ADVANCE_AND_B_SUPPORT_PUSH","A_LOWER","A_CONTACT_HOLD","B_LIFT","B_ADVANCE_AND_A_SUPPORT_PUSH","B_LOWER","FINAL_HOLD"};
 const std::array<double,8> times={2.2,1.7,2.2,.5,2.2,1.7,2.2,.5};
 const std::array<Joints,8> goals={posture(startup?0:-3,35,startup?0:20,0),posture(20,35,-3,0),posture(20,0,-3,0),posture(20,0,-3,0),posture(20,0,-3,35),posture(-3,0,20,35),posture(-3,0,20,0),posture(-3,0,20,0)};
 require(rows.size()==8,"Eight unchanged S3 angle rows required");for(int i=0;i<8;++i)require(rows[i].name==names[i]&&rows[i].duration==times[i]&&rows[i].q==goals[i],"Unapproved S3 angle/sign/source-table change");
}
struct Channel {
 int axis,cycle,half;std::string kind;double begin,end,start,goal,duration;CoordinatedCurve curve;
 Channel(int k,int c,int h,std::string type,double b,double length,double from,double to,const Limits& limits)
 :axis(k),cycle(c),half(h),kind(type),begin(b),end(b+length),start(from),goal(to),duration(length),
 curve([&]{Joints q{};q[k]=from;return q;}(),[&]{Joints q{};q[k]=to;return q;}(),limits,length,(type=="ADVANCE_AND_SUPPORT")){}
};
struct Segment {int cycle;std::size_t within;double begin,end;Target target;Joints start;};
struct Cycle {int number;bool startup;double begin,end;Joints start_ref,end_ref;};
class Plan {
 std::array<std::vector<std::size_t>,16> track;
 void add(int k,int cycle,int half,const std::string& kind,double begin,double length,double from,double to,const Limits& limits){
  if(!track[k].empty()){const auto& prev=channels[track[k].back()];require(prev.end<=begin+1e-10,"Overlapping references on one axis");require(prev.goal==from,"Axis reference position jump");}
  else require(from==0,"Initial reference must start at home");
  track[k].push_back(channels.size());channels.emplace_back(k,cycle,half,kind,begin,length,from,to,limits);
 }
 public:
 std::vector<Channel> channels;std::vector<Segment> segments;std::vector<Cycle> cycles;
 bool first_group_only;
 Plan(const std::vector<Target>& startup,const std::vector<Target>& steady,int count,const Limits& limits,const Candidate& parameters,bool first_only=false):first_group_only(first_only){
  require(count==1||count==2||count==4||count==8,"Only gated 1/2/4/8 cycles");require(!first_only||count==1,"Single-group is an independent diagnostic");
  require(std::isfinite(parameters.stance_shift)&&parameters.stance_shift==0,"Only original joint-pair timing");validate_table(startup,true);validate_table(steady,false);Joints from{};
  for(int c=1;c<=count;++c){const double begin=3+(c-1)*v2_design::period;const auto& rows=c==1?startup:steady;Cycle cy{c,c==1,begin,0,from,{}};
   for(int h=0;h<(first_only?1:2);++h){const double hb=begin+h*v2_design::half_period;const int index=h*4;
    for(int k=0;k<16;++k){const int j=k%4;const bool bend=j==1||j==3;
     if(bend){if(rows[index].q[k]!=from[k]){add(k,c,h,"BEND_LIFT",hb+(j==3?v2_design::j4_delay:0),v2_design::lift,from[k],rows[index].q[k],limits);add(k,c,h,"BEND_LOWER",hb+v2_design::lift+(j==3?v2_design::j4_delay:0),v2_design::lower,rows[index].q[k],rows[index+2].q[k],limits);}}
     else {const bool active=(k/4==0||k/4==3)==(h==0);const double shift=j==2&&!active?parameters.stance_shift:0;add(k,c,h,"ADVANCE_AND_SUPPORT",hb+v2_design::advance_begin+shift,v2_design::travel,from[k],rows[index+1].q[k],limits);}
    }
    from=rows[index+3].q;
    // Four observation labels per group. References are evaluated from independent channels,
    // never by rest-to-rest interpolation between these intermediate full-vector snapshots.
    const std::array<double,5> edges={0,v2_design::advance_begin,v2_design::lift,v2_design::lower_end+v2_design::j4_delay,v2_design::half_period};
    for(int j=0;j<4;++j)segments.push_back({c,std::size_t(index+j),hb+edges[j],hb+edges[j+1],{rows[index+j].name,edges[j+1]-edges[j],{}},{}});
   }
   cy.end=begin+(first_only?v2_design::half_period:v2_design::period);cy.end_ref=from;cycles.push_back(cy);
  }
  for(auto& s:segments){s.start=sample_side(s.begin,false).q;s.target.q=sample_side(s.end,true).q;}
  for(const auto& ch:channels){auto left=sample_side(ch.begin,true),right=sample_side(ch.begin,false);require(left.q==right.q&&left.dq==right.dq&&left.ddq==right.ddq,"Channel start C2 failure");
   left=sample_side(ch.end,true);right=sample_side(ch.end,false);require(left.q==right.q&&left.dq==right.dq&&left.ddq==right.ddq,"Channel end C2 failure");}
  for(std::size_t c=1;c<cycles.size();++c)require(cycles[c].start_ref==cycles[c-1].end_ref&&cycles[c].start_ref==cycles[c].end_ref,"Cycle reference orbit discontinuity");
 }
 double total()const{return cycles.back().end;}
 std::size_t index(double t)const{require(std::isfinite(t)&&t>=3,"Invalid stage time");std::size_t i=0;while(i+1<segments.size()&&t>=segments[i].end-1e-10)++i;return i;}
 Reference sample_side(double t,bool left)const{
  require(std::isfinite(t)&&t>=0,"Invalid reference time");Reference r;
  for(int k=0;k<16;++k)for(auto n:track[k]){const auto& ch=channels[n];const bool at_begin=std::abs(t-ch.begin)<1e-10,at_end=std::abs(t-ch.end)<1e-10;
   if(t<ch.begin-1e-10||(left&&at_begin))break;
   if(t>ch.end+1e-10||(!left&&at_end)){r.q[k]=ch.goal;r.dq[k]=r.ddq[k]=0;continue;}
   const double elapsed=at_begin?0:at_end?ch.duration:std::clamp(t-ch.begin,0.,ch.duration);auto x=ch.curve.sample(elapsed);r.q[k]=x.q[k];r.dq[k]=x.dq[k];r.ddq[k]=x.ddq[k];break;
  }r.complete=t>=total();return r;
 }
 Reference sample(double t)const{return sample_side(t,false);}
 std::string channel_state(double t)const{
  if(t<3)return "J2/J4 HOLD; J1/J3 HOLD";const auto& s=segments[index(std::min(t,total()))];const double hb=cycles[s.cycle-1].begin+(s.within>=4?v2_design::half_period:0),u=t-hb;
  return std::string("J2/J4 ")+(u<v2_design::lift?"LIFT":u<v2_design::lower_end+v2_design::j4_delay?"LOWER":"HOLD")+"; J1/J3 "+(u<v2_design::advance_begin?"WAIT":u<v2_design::advance_begin+v2_design::travel?"ADVANCE+SUPPORT":"HOLD");
 }
};

struct FootTracker {
  std::array<double,4> air{},max_air{},bottom_max{},forward_max{},confirm{},touch_dx{},touch_t{};
  std::array<double,2> both_air{},max_both_air{};
  std::array<std::array<unsigned long,4>,2> support{},samples{};
  std::array<double,4> support_min{},support_loss{};
  std::array<std::array<double,3>,4> origin{};
  FootTracker(){touch_t.fill(-1);support_min.fill(1e9);}
  template<class Observation> void update(const Observation& o,double dt,double t,const std::string& phase){
    std::array<bool,2> both={o.bottom[0]>.003&&o.force[0]<1&&o.bottom[3]>.003&&o.force[3]<1,o.bottom[1]>.003&&o.force[1]<1&&o.bottom[2]>.003&&o.force[2]<1};
    for(int pair=0;pair<2;++pair){both_air[pair]=both[pair]?both_air[pair]+dt:0;max_both_air[pair]=std::max(max_both_air[pair],both_air[pair]);}
    for(int leg=0;leg<4;++leg){
      const bool flying=o.bottom[leg]>.003&&o.force[leg]<1;
      air[leg]=flying?air[leg]+dt:0;max_air[leg]=std::max(max_air[leg],air[leg]);bottom_max[leg]=std::max(bottom_max[leg],o.bottom[leg]);
      if(flying)forward_max[leg]=std::max(forward_max[leg],o.feet[leg][0]-origin[leg][0]);
      if(max_air[leg]>=.15){confirm[leg]=o.force[leg]>=5?confirm[leg]+dt:0;
        const bool lowering=((leg==0||leg==3)&&phase=="A_LOWER")||((leg==1||leg==2)&&phase=="B_LOWER");
        if(lowering&&confirm[leg]>=.05&&touch_t[leg]<0){touch_t[leg]=t;touch_dx[leg]=o.feet[leg][0]-origin[leg][0];}}
      bool supporting=false;
      for(int pair=0;pair<2;++pair)if(both[pair]){++samples[pair][leg];
        if(o.force[leg]>=5)++support[pair][leg];
        if((pair==0&&(leg==1||leg==2))||(pair==1&&(leg==0||leg==3))){supporting=true;support_min[leg]=std::min(support_min[leg],o.force[leg]);}}
      support_loss[leg]=supporting&&o.force[leg]<5?support_loss[leg]+dt:0;
      require(support_loss[leg]<.05,"DIAGONAL_SUPPORT_LOSS_"+std::string(cfg::legs[leg]));
    }
  }
  bool landed(int pair)const{
    const int a=pair==0?0:1,b=pair==0?3:2;
    return max_both_air[pair]>=.15&&confirm[a]>=.05&&confirm[b]>=.05&&touch_t[a]>=0&&touch_t[b]>=0&&touch_dx[a]>=.005&&touch_dx[b]>=.005;
  }
  bool complete()const{
    if(!landed(0)||!landed(1))return false;
    for(int leg=0;leg<4;++leg)if(max_air[leg]<.15||forward_max[leg]<.005)return false;
    for(int pair=0;pair<2;++pair)for(int leg=0;leg<4;++leg)if((pair==0&&(leg==1||leg==2))||(pair==1&&(leg==0||leg==3)))
      if(!samples[pair][leg]||double(support[pair][leg])/samples[pair][leg]<.95)return false;
    return true;
  }
};
} // namespace angle_v18

