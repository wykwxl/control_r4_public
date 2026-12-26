#include "study_plan.hpp"
#include <iostream>
#include <iomanip>
using namespace angle_v18;
extern "C" void v20_state(double,double*);
extern "C" int v20_channel_count();
extern "C" void v20_channel(int,double*);
int main(){try{
 Limits l;for(int k=0;k<16;++k){l.minimum[k]=rad(k%4==1?-70:-90);l.maximum[k]=-l.minimum[k];}l.velocity.fill(rad(30));l.acceleration.fill(rad(50));
 StudyPlan p(read_table(std::filesystem::path(TABLE_ROOT)/"S3/startup_cycle.csv"),read_table(std::filesystem::path(TABLE_ROOT)/"S3/steady_cycle.csv"),8,l,candidate("V23_80"),false,.85,1);
 require(v20_channel_count()==int(p.channels.size()),"Channel count must match baseline");
 std::vector<double> knots={0,3,67};
 for(int i=0;i<int(p.channels.size());++i){const auto& c=p.channels[i];double b[7];v20_channel(i,b);require(c.axis==b[0]&&c.cycle==b[1]&&c.half==b[2]&&c.start==b[5]&&c.goal==b[6],"All channel endpoints/signs/roles identical to V2.0");require(std::abs(3+(c.begin-3)*23/20-b[3])<5e-14&&std::abs(3+(c.end-3)*23/20-b[4])<5e-14,"Exact 20/23 timing transform");knots.push_back(c.begin);knots.push_back(c.end);}
 for(const auto& c:p.cycles){knots.push_back(c.begin);knots.push_back(c.begin+4);knots.push_back(c.end);}
 double error[4]{};unsigned long checks=0,jerk_checks=0;
 auto compare=[&](double t,bool jerk_check){for(double knot:knots)if(std::abs(t-knot)<1e-8)jerk_check=false;auto r=p.sample(t);double old[64];v20_state(t<3?t:3+(t-3)*23/20,old);Joints jerk{};if(jerk_check)for(const auto& c:p.channels)if(t>=c.begin&&t<c.end)jerk[c.axis]=c.curve.jerk(t-c.begin)[c.axis];
  for(int k=0;k<16;++k){error[0]=std::max(error[0],std::abs(r.q[k]-old[k]));error[1]=std::max(error[1],std::abs(r.dq[k]-old[16+k]*1.15));error[2]=std::max(error[2],std::abs(r.ddq[k]-old[32+k]*1.15*1.15));if(jerk_check)error[3]=std::max(error[3],std::abs(jerk[k]-old[48+k]*1.15*1.15*1.15));}++checks;if(jerk_check)++jerk_checks;};
 for(int tick=0;tick<=67000;++tick){double t=tick*.001;bool away=true;for(double knot:knots)if(std::abs(t-knot)<1e-8){away=false;break;}compare(t,away);}
 for(double t:knots)for(double offset:{-1e-8,0.,1e-8})if(t+offset>=0&&t+offset<=67)compare(t+offset,false);
 for(const auto& c:p.channels)for(int i=1;i<1000;++i)compare(c.begin+c.duration*i/1000.,true);
 std::cout<<std::setprecision(17)<<"Measured mapping residuals q/dq/ddq/jerk: "<<error[0]<<' '<<error[1]<<' '<<error[2]<<' '<<error[3]<<'\n';
 require(error[0]<1e-12&&error[1]<1e-11&&error[2]<1e-10&&error[3]<1e-8,"Time-mapped reference differs from V2.0");
 std::cout<<std::setprecision(17)<<"PASS path equivalence against SHA-verified, namespace-isolated unchanged V2.0 math\nchannels="<<p.channels.size()<<" sample_times="<<checks<<" jerk_interior_times="<<jerk_checks<<" max_q_error_rad="<<error[0]<<" max_dq_scaled_error_rad_s="<<error[1]<<" max_ddq_scaled_error_rad_s2="<<error[2]<<" max_jerk_scaled_error_rad_s3="<<error[3]<<"\nAll 16 endpoints bitwise equal; startup/steady/half/cycle boundaries checked. C2 only; jerk evaluated away from its allowed boundary jumps.\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
