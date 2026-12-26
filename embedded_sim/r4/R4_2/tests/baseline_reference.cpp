// Unchanged V2.0 mathematical headers are copied and SHA checked at bootstrap.
// Separate namespaces isolate their inline symbols from the new reference planner.
#define angle_v1 baseline_v20_math
#define angle_v18 baseline_v20_reference
#define v2_design baseline_v20_design
#define StudyPlan BaselineV20StudyPlan
#include "study_plan.hpp"
#undef angle_v1
#undef angle_v18
#undef v2_design
#undef StudyPlan
namespace {
auto make_plan(){using namespace baseline_v20_reference;Limits l;for(int k=0;k<16;++k){l.minimum[k]=rad(k%4==1?-70:-90);l.maximum[k]=-l.minimum[k];}l.velocity.fill(rad(30));l.acceleration.fill(rad(50));return BaselineV20StudyPlan(read_table(std::filesystem::path(BASELINE_TABLE_ROOT)/"S3/startup_cycle.csv"),read_table(std::filesystem::path(BASELINE_TABLE_ROOT)/"S3/steady_cycle.csv"),8,l,candidate("V2_92"),false,.85,1);}
const auto baseline=make_plan();
}
extern "C" void v20_state(double t,double* out){
 auto r=baseline.sample(t);for(int k=0;k<16;++k){out[k]=r.q[k];out[k+16]=r.dq[k];out[k+32]=r.ddq[k];out[k+48]=0;}
 for(const auto& c:baseline.channels)if(t>=c.begin&&t<c.end){double u=(t-c.begin)/c.duration;double jerk=c.kind=="ADVANCE_AND_SUPPORT"?66-432*u+540*u*u-120*u*u*u:60-360*u+360*u*u;out[c.axis+48]=(c.goal-c.start)*jerk/c.duration/c.duration/c.duration;}
}
extern "C" int v20_channel_count(){return int(baseline.channels.size());}
extern "C" void v20_channel(int i,double* out){auto& c=baseline.channels.at(i);out[0]=c.axis;out[1]=c.cycle;out[2]=c.half;out[3]=c.begin;out[4]=c.end;out[5]=c.start;out[6]=c.goal;}
