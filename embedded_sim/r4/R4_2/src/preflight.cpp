#include "common.hpp"
#include "study_plan.hpp"
using namespace angle_v18;
namespace {
struct Pair {int a,b; bool floor,mesh; double baseline=1,minimum=1,worsening=0; std::string phase;double time=0;Joints q_at_min{};std::array<double,3> contact_pos{},geom_a_pos{},geom_b_pos{};};
double distance(const mjModel* m,const mjData* d,int a,int b,std::array<double,3>* point=nullptr){
  int ta=m->geom_type[a],tb=m->geom_type[b];if(ta>tb){std::swap(ta,tb);std::swap(a,b);}
  auto fn=mjCOLLISIONFUNC[ta][tb];if(!fn)return 1;
  mjContact contacts[mjMAXCONPAIR]{};int count=fn(m,d,contacts,a,b,.001);
  double result=1;for(int i=0;i<count;++i)if(contacts[i].dist<result){result=contacts[i].dist;if(point)for(int k=0;k<3;++k)(*point)[k]=contacts[i].pos[k];}return result;
}
bool excluded(const mjModel* m,int a,int b){
  if(a==b||m->body_parentid[a]==b||m->body_parentid[b]==a)return true;
  if(a>b)std::swap(a,b);int signature=(a<<16)+b;
  for(int i=0;i<m->nexclude;++i)if(m->exclude_signature[i]==signature)return true;return false;
}
}
int main(int argc,char** argv){try{
  ensure(argc==5,"Usage: preflight NEW_OUTPUT_DIR ALPHA3 ALPHA4 STANCE_SHIFT"); double alpha3=std::stod(argv[2]),alpha4=std::stod(argv[3]);ensure(alpha3==.85&&alpha4==1,"Study alpha");const std::string scheme="V23_80";auto parameters=candidate(scheme);parameters.stance_shift=std::stod(argv[4]);ensure(parameters.stance_shift==0,"Only approved shifts");fs::path out=argv[1];ensure(inside_project(out)&&!fs::exists(out),"New V23 preflight output required");fs::create_directories(out);
  ensure(file_sha256(ANGLE_DEFAULT_MODEL)==cfg::formal_model_sha,"Formal model SHA mismatch");
  char error[2048]{};std::unique_ptr<mjModel,decltype(&mj_deleteModel)> m(mj_loadXML(ANGLE_DEFAULT_MODEL,nullptr,error,sizeof(error)),mj_deleteModel);ensure(bool(m),error);
  Mapping map(m.get());map.write(out/"mapping.json",m.get());StudyPlan plan(read_table(fs::path(ANGLE_PROJECT_ROOT)/"tables/S3/startup_cycle.csv"),read_table(fs::path(ANGLE_PROJECT_ROOT)/"tables/S3/steady_cycle.csv"),8,map.limits,parameters,false,alpha3,alpha4);
  std::ofstream peaks(out/"analytic_peaks.csv"),bound(out/"boundaries.csv"),states(out/"boundary_states.csv");
  peaks<<std::setprecision(17)<<"cycle,half,kind,joint,begin_s,end_s,start_deg,goal_deg,delta_deg,velocity_peak_deg_s,velocity_time_s,acceleration_peak_deg_s2,acceleration_time_s,jerk_peak_deg_s3,jerk_time_s,velocity_bound_deg_s,acceleration_bound_deg_s2,jerk_bound_deg_s3,historical_gate_would_reject\n";
  bound<<std::setprecision(17)<<"time_s,max_q_jump_rad,max_dq_jump_rad_s,max_ddq_jump_rad_s2\n";
  states<<std::setprecision(17)<<"time_s,joint,left_q_rad,right_q_rad,left_dq_rad_s,right_dq_rad_s,left_ddq_rad_s2,right_ddq_rad_s2\n";
  int old_rejections=0;double vmax=0,amax=0,jmax=0;std::vector<double> knots={3,plan.total()};
  for(const auto& ch:plan.channels){int k=ch.axis;auto e=ch.curve.extrema();double delta=std::abs(ch.goal-ch.start)/rad(1),v=e.pv.magnitude*delta/ch.duration,a=e.pa.magnitude*delta/ch.duration/ch.duration,j=e.pj.magnitude*delta/ch.duration/ch.duration/ch.duration;
    bool old_reject=v>30||a>50;old_rejections+=old_reject;vmax=std::max(vmax,v);amax=std::max(amax,a);jmax=std::max(jmax,j);
    peaks<<ch.cycle<<','<<ch.half<<','<<ch.kind<<','<<map.name[k]<<','<<ch.begin<<','<<ch.end<<','<<ch.start/rad(1)<<','<<ch.goal/rad(1)<<','<<(ch.goal-ch.start)/rad(1)<<','<<v<<','<<ch.begin+e.pv.u*ch.duration<<','<<a<<','<<ch.begin+e.pa.u*ch.duration<<','<<j<<','<<ch.begin+e.pj.u*ch.duration<<','<<ch.curve.peak_velocity()[k]/rad(1)<<','<<ch.curve.peak_acceleration()[k]/rad(1)<<','<<ch.curve.peak_jerk()[k]/rad(1)<<','<<old_reject<<'\n';knots.push_back(ch.begin);knots.push_back(ch.end);
  }
  for(const auto& sg:plan.segments){knots.push_back(sg.begin);knots.push_back(sg.end);}std::sort(knots.begin(),knots.end());knots.erase(std::unique(knots.begin(),knots.end()),knots.end());
  for(double t:knots){auto left=plan.sample_side(t,true),right=plan.sample_side(t,false);ensure(left.q==right.q&&left.dq==right.dq&&left.ddq==right.ddq,"Reference C2 failure");bound<<t<<",0,0,0\n";for(int k=0;k<16;++k)states<<t<<','<<map.name[k]<<','<<left.q[k]<<','<<right.q[k]<<','<<left.dq[k]<<','<<right.dq[k]<<','<<left.ddq[k]<<','<<right.ddq[k]<<'\n';}
  std::ofstream refs(out/"references_1khz.csv");refs<<std::setprecision(17)<<"time_s";for(const char* field:{"q_ref_rad","dq_ref_rad_s","ddq_ref_rad_s2","jerk_ref_rad_s3"})for(const auto& n:map.name)refs<<','<<n<<'_'<<field;refs<<'\n';
  for(int tick=0;tick<=int(std::llround(plan.total()*1000));++tick){double t=tick*.001;auto r=plan.sample(t);Joints jerk{};for(const auto& ch:plan.channels)if(t>=ch.begin&&t<ch.end)jerk[ch.axis]=ch.curve.jerk(t-ch.begin)[ch.axis];refs<<t;for(const auto* q:{&r.q,&r.dq,&r.ddq,&jerk})for(double v:*q){ensure(std::isfinite(v),"Nonfinite reference derivative");refs<<','<<v;}refs<<'\n';}refs.close();
  std::ofstream math(out/"math_summary.json");math<<std::setprecision(17)<<"{\"passed\":true,\"candidate\":\"V23_80\",\"period_s\":8,\"half_period_s\":4,\"static_s\":3,\"eight_cycle_total_s\":"<<plan.total()<<",\"historical_planning_gates_enabled\":false,\"historical_velocity_deg_s\":30,\"historical_acceleration_deg_s2\":50,\"historical_rejected_channels\":"<<old_rejections<<",\"peak_velocity_deg_s\":"<<vmax<<",\"peak_acceleration_deg_s2\":"<<amax<<",\"peak_jerk_deg_s3\":"<<jmax<<",\"c2_passed\":true,\"monotone_position_limits_passed\":true,\"extrema_method\":\"Derivative polynomial roots and endpoints, independently enclosed by Bernstein subdivision bounds. C2 only; one-sided endpoint jerk is finite but can jump.\"}\n";math.close();
  std::ofstream cycle_plan(out/"cycle_reference_states.csv");cycle_plan<<std::setprecision(17)<<"cycle,kind,begin_s,end_s,endpoint";for(const auto& n:map.name)cycle_plan<<','<<n<<"_rad";cycle_plan<<'\n';for(const auto& cy:plan.cycles)for(int endpoint=0;endpoint<2;++endpoint){cycle_plan<<cy.number<<','<<(cy.startup?"startup":"steady")<<','<<cy.begin<<','<<cy.end<<','<<(endpoint?"end":"start");for(double q:(endpoint?cy.end_ref:cy.start_ref))cycle_plan<<','<<q;cycle_plan<<'\n';}
  // Scratch-only FK. No scratch data is ever reused as a dynamical initial state.
  std::unique_ptr<mjData,decltype(&mj_deleteData)> d(mj_makeData(m.get()),mj_deleteData);mj_resetDataKeyframe(m.get(),d.get(),map.home);mj_forward(m.get(),d.get());
  std::vector<Pair> pairs;
  for(int a=0;a<m->ngeom;++a)for(int b=a+1;b<m->ngeom;++b){
    bool floor=a==map.floor||b==map.floor,ma=m->geom_type[a]==mjGEOM_MESH,mb=m->geom_type[b]==mjGEOM_MESH;
    if(!floor&&(ma!=mb||excluded(m.get(),m->geom_bodyid[a],m->geom_bodyid[b])))continue;
    if(!floor&&m->geom_bodyid[a]==0&&m->geom_bodyid[b]==0)continue;
    // Native proxy pairs and separate CAD convex-hull pairs; no mixed proxy/visual duplicates.
    Pair p{a,b,floor,ma||mb};p.baseline=distance(m.get(),d.get(),a,b);p.minimum=p.baseline;pairs.push_back(p);
  }
  std::ofstream feet(out/"fk_feet.csv");feet<<std::setprecision(17)<<"cycle,phase,time_s,leg,x_m,y_m,sole_site_z_m,bottom_z_m,sole_tilt_deg,sole_roll_deg,sole_pitch_deg,sole_yaw_deg\n";
  std::array<double,4> maxbottom{},minbottom{},maxtilt{},minx{},maxx{};minbottom.fill(1);minx.fill(1);maxx.fill(-1);
  int samples=0,native_bad=0;double native_min=1;
  std::ofstream witness(out/"geometry_witnesses.csv");witness<<std::setprecision(17)<<"cycle,phase,time_s,geom_a,geom_b,category,distance_m,new_penetration_m,px_m,py_m,pz_m";for(const auto& n:map.name)witness<<','<<n<<"_deg";witness<<'\n';
  // 2 ms reference sampling including every endpoint, dense enough to resolve this smooth low-frequency path.
  for(const auto& s:plan.segments){int n=std::llround(s.target.duration/.002);for(int i=0;i<=n;++i){
    double elapsed=s.target.duration*i/n,time=s.begin+elapsed;auto ref=plan.sample(time);
    for(int k=0;k<16;++k){ensure(ref.q[k]>=map.limits.minimum[k]&&ref.q[k]<=map.limits.maximum[k],"FK joint limit");d->qpos[map.qpos[k]]=ref.q[k];}mj_forward(m.get(),d.get());++samples;
    for(int c=0;c<d->ncon;++c){auto& con=d->contact[c];bool sole=false;for(int g:map.sole)if((con.geom1==map.floor&&con.geom2==g)||(con.geom2==map.floor&&con.geom1==g))sole=true;
      if(!sole){native_min=std::min(native_min,double(con.dist));if(con.dist<-cfg::max_penetration)++native_bad;}}
    for(int leg=0;leg<4;++leg){int g=map.sole[leg];auto* r=d->geom_xmat+9*g;double bottom=d->geom_xpos[3*g+2];for(int j=0;j<3;++j)bottom-=std::abs(r[6+j])*m->geom_size[3*g+j];double tilt=std::acos(std::clamp(double(r[8]),-1.,1.))/rad(1);auto* xyz=d->site_xpos+3*map.site[leg];
      maxbottom[leg]=std::max(maxbottom[leg],bottom);minbottom[leg]=std::min(minbottom[leg],bottom);maxtilt[leg]=std::max(maxtilt[leg],tilt);minx[leg]=std::min(minx[leg],xyz[0]);maxx[leg]=std::max(maxx[leg],xyz[0]);
      feet<<s.cycle<<','<<s.target.name<<','<<time<<','<<cfg::legs[leg]<<','<<xyz[0]<<','<<xyz[1]<<','<<xyz[2]<<','<<bottom<<','<<tilt<<','<<std::atan2(r[7],r[8])/rad(1)<<','<<std::asin(std::clamp(-double(r[6]),-1.,1.))/rad(1)<<','<<std::atan2(r[3],r[0])/rad(1)<<'\n';}
    for(auto& p:pairs){if(p.mesh&&i%10&&i!=n)continue; // CAD convex hulls every20ms, proxies every2ms.
      if(!p.floor){auto* a=d->geom_xpos+3*p.a;auto* b=d->geom_xpos+3*p.b;double sq=0;for(int j=0;j<3;++j)sq+=(a[j]-b[j])*(a[j]-b[j]);double radius=m->geom_rbound[p.a]+m->geom_rbound[p.b]+.001;if(sq>radius*radius)continue;}
      std::array<double,3> point{};double val=distance(m.get(),d.get(),p.a,p.b,&point);if(val<p.minimum){p.minimum=val;p.phase=s.target.name;p.time=time;p.q_at_min=ref.q;p.contact_pos=point;for(int k=0;k<3;++k){p.geom_a_pos[k]=d->geom_xpos[3*p.a+k];p.geom_b_pos[k]=d->geom_xpos[3*p.b+k];}}
      if(val<std::min(0.,p.baseline)-1e-6){witness<<s.cycle<<','<<s.target.name<<','<<time<<','<<mj_id2name(m.get(),mjOBJ_GEOM,p.a)<<','<<mj_id2name(m.get(),mjOBJ_GEOM,p.b)<<','<<(p.mesh?"cad_convex_hull":"collision_proxy")<<','<<val<<','<<std::min(0.,p.baseline)-val;for(double x:point)witness<<','<<x;for(double q:ref.q)witness<<','<<q/rad(1);witness<<'\n';}p.worsening=std::max(p.worsening,std::min(0.,p.baseline)-val);
    }
  }}
  std::ofstream collisions(out/"geometry_pairs.csv");collisions<<std::setprecision(17)<<"geom_a,geom_b,category,home_distance_m,min_path_distance_m,new_penetration_m,phase,time_s\n";int proxybad=0,cadbad=0,newmicro=0;
  std::ofstream anomalies(out/"geometry_anomaly_poses.json");anomalies<<'[';bool first_anomaly=true;
  for(auto& p:pairs){if(p.minimum<.001){collisions<<mj_id2name(m.get(),mjOBJ_GEOM,p.a)<<','<<mj_id2name(m.get(),mjOBJ_GEOM,p.b)<<','<<(p.mesh?"cad_convex_hull":"collision_proxy")<<(p.floor?"_floor":"_body_pair")<<','<<p.baseline<<','<<p.minimum<<','<<p.worsening<<','<<p.phase<<','<<p.time<<'\n';}
    if(p.worsening>1e-6){++newmicro;if(!first_anomaly)anomalies<<',';first_anomaly=false;anomalies<<"{\"geom_a\":"<<quote(mj_id2name(m.get(),mjOBJ_GEOM,p.a))<<",\"geom_b\":"<<quote(mj_id2name(m.get(),mjOBJ_GEOM,p.b))<<",\"time_s\":"<<p.time<<",\"depth_m\":"<<p.worsening<<",\"q_ref_rad\":";array_json(anomalies,p.q_at_min);anomalies<<",\"q_ref_deg\":";auto degrees=p.q_at_min;for(auto& q:degrees)q/=rad(1);array_json(anomalies,degrees);anomalies<<",\"contact_world_m\":";array_json(anomalies,p.contact_pos);anomalies<<",\"geom_a_world_m\":";array_json(anomalies,p.geom_a_pos);anomalies<<",\"geom_b_world_m\":";array_json(anomalies,p.geom_b_pos);anomalies<<",\"phase\":"<<quote(p.phase)<<",\"category\":"<<quote(p.mesh?"cad_convex_hull":"collision_proxy")<<",\"geom_a_id\":"<<p.a<<",\"geom_b_id\":"<<p.b<<",\"geom_a_contype\":"<<m->geom_contype[p.a]<<",\"geom_a_conaffinity\":"<<m->geom_conaffinity[p.a]<<",\"geom_b_contype\":"<<m->geom_contype[p.b]<<",\"geom_b_conaffinity\":"<<m->geom_conaffinity[p.b]<<'}';}
    if(p.worsening>cfg::max_penetration){if(p.mesh)++cadbad;else ++proxybad;}}
  anomalies<<"]\n";
  bool solebad=*std::min_element(minbottom.begin(),minbottom.end())<-cfg::max_penetration;bool passed=!solebad&&!native_bad&&!proxybad&&!cadbad&&!newmicro;
  std::ofstream summary(out/"summary.json");summary<<std::setprecision(17)<<"{\"passed\":"<<(passed?"true":"false")<<",\"model_sha256\":"<<quote(cfg::formal_model_sha)<<",\"alpha3\":"<<alpha3<<",\"stance_shift_s\":"<<parameters.stance_shift<<",\"alpha4\":"<<alpha4<<",\"shape_alpha\":"<<v2_design::shape_alpha<<",\"j4_delay_s\":"<<v2_design::j4_delay<<",\"old_limit_rejected_segments\":"<<old_rejections<<",\"historical_planning_gates_enabled\":false,\"math_position_c2_passed\":true,\"peak_ref_velocity_deg_s\":"<<vmax<<",\"peak_ref_acceleration_deg_s2\":"<<amax<<",\"c2_passed\":true,\"fk_samples\":"<<samples<<",\"native_bad_contacts\":"<<native_bad<<",\"native_min_distance_m\":"<<native_min<<",\"new_proxy_penetration_pairs\":"<<proxybad<<",\"new_cad_hull_penetration_pairs\":"<<cadbad<<",\"new_micro_penetration_pairs\":"<<newmicro<<",\"sole_below_minus5mm\":"<<(solebad?"true":"false")<<",\"max_sole_bottom_z_m\":";array_json(summary,maxbottom);summary<<",\"min_sole_bottom_z_m\":";array_json(summary,minbottom);summary<<",\"max_sole_tilt_deg\":";array_json(summary,maxtilt);summary<<",\"min_sole_x_m\":";array_json(summary,minx);summary<<",\"max_sole_x_m\":";array_json(summary,maxx);summary<<",\"note\":\"Fixed home base scratch FK, not loaded motion. XML structural excludes retained; CAD convex hull check is conservative, not exact surface certification. Existing home proxy-floor overlap is reported separately from new penetration.\"}\n";
  summary.close();
  if(passed){std::ofstream cert(out/"passed.cert");cert<<"R4_V23_PREFLIGHT_1\n"<<scheme<<'\n'<<cfg::formal_model_sha<<'\n'<<file_sha256("/proc/self/exe")<<'\n'<<file_sha256((fs::path(ANGLE_PROJECT_ROOT)/"tables"/"S3"/"startup_cycle.csv").string())<<'\n'<<file_sha256((fs::path(ANGLE_PROJECT_ROOT)/"tables"/"S3"/"steady_cycle.csv").string())<<'\n'<<file_sha256((out/"summary.json").string())<<'\n'<<alpha3<<'\n'<<alpha4<<'\n';}
  std::cout<<"V23 PREFLIGHT "<<(passed?"PASS":"BLOCKED")<<" samples="<<samples<<" native="<<native_bad<<" proxy="<<proxybad<<" cad_hull="<<cadbad<<" new_micro="<<newmicro<<" sole_bad="<<solebad<<std::endl;return passed?0:1;
}catch(const std::exception& e){std::cerr<<"FATAL "<<e.what()<<'\n';return 2;}}


