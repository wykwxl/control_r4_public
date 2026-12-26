// 功能与用途：运行R4_2旧版关节角轨迹动力学仿真与可视化，保留离线对照用途。
#include "common.hpp"
#include <cctype>
#include <iterator>
#include "gui_scheduler.hpp"
#include "study_plan.hpp"
#include "contact_recorder.hpp"
using namespace angle_v18;
namespace {

struct RunOptions {
  fs::path output,prerequisite,validated,preflight,previous_candidate;
  std::string experiment,scheme="V23_80";
  double lower=v2_design::lower;
  double alpha3=.85,alpha4=1;double stance_shift=0;
  int cycles=1;
  bool gui=false,paused=false,exit_on_complete=false;
  int render_fps=60,vsync=0;std::string render_schedule="realtime";double playback_speed=1;bool fast_hud=true,threaded_gui=true;
  Candidate parameters=candidate("V23_80");
};
double parse_alpha(const std::string& value){
  std::size_t used=0;const double result=std::stod(value,&used);
  ensure(used==value.size()&&std::isfinite(result)&&(result==.85||result==.90||result==1),"J3 alpha must be 0.85,0.90,0.95 or fixed baseline 0.75,1");return result;
}
double requested_shift=0;
std::string profile_name(double){return "V23_80";}
RunOptions parse_options(int argc,char** argv){
  RunOptions o;bool mode=false;
  for(int i=1;i<argc;++i){
    const std::string a=argv[i];auto value=[&](){ensure(i+1<argc,"Missing "+a);return std::string(argv[++i]);};
    if(a=="--gui"||a=="--headless"){ensure(!mode,"Select one display mode");mode=true;o.gui=a=="--gui";}
    else if(a=="--scheme")o.scheme=value();
    else if(a=="--stance-shift"){auto v=value();std::size_t n=0;o.stance_shift=std::stod(v,&n);ensure(n==v.size()&&std::isfinite(o.stance_shift)&&(o.stance_shift==0||o.stance_shift==-.1||o.stance_shift==.1),"Only -0.10,0,+0.10 stance shift");}
    else if(a=="--alpha3")o.alpha3=parse_alpha(value());
    else if(a=="--alpha4")o.alpha4=parse_alpha(value());
    else if(a=="--cycles"){auto count=value();ensure(count=="0"||count=="1"||count=="2"||count=="4"||count=="8","Cycles 0(static)/1/2/4/8 only");o.cycles=std::stoi(count);}
    else if(a=="--output")o.output=value();
    else if(a=="--single-group")o.experiment="B";
    else if(a=="--prerequisite")o.prerequisite=value();
    else if(a=="--preflight-evidence")o.preflight=value();
    else if(a=="--validated-evidence")o.validated=value();
    else if(a=="--start-paused")o.paused=true;
    else if(a=="--render-fps"){const std::string s=value();ensure(s=="15"||s=="20"||s=="30"||s=="60","Invalid render fps");o.render_fps=std::stoi(s);}
    else if(a=="--vsync"){const std::string s=value();ensure(s=="0"||s=="1","VSync 0/1 only");o.vsync=std::stoi(s);}
    else if(a=="--render-schedule"){o.render_schedule=value();ensure(o.render_schedule=="realtime"||o.render_schedule=="legacy","Invalid render schedule");}
    else if(a=="--exit-on-complete")o.exit_on_complete=true;
    else if(a=="--playback-speed"){o.playback_speed=std::stod(value());ensure(std::isfinite(o.playback_speed)&&o.playback_speed==1,"V23 requires true 1x playback");}
    else if(a=="--hud"){const auto v=value();ensure(v=="fast"||v=="legacy","hud must be fast or legacy");o.fast_hud=v=="fast";}
    else if(a=="--gui-thread"){const auto v=value();ensure(v=="main"||v=="serial","gui-thread must be main or serial");o.threaded_gui=v=="main";}
    else if(a=="--help"){std::cout<<"SIM_ONLY --headless|--gui --scheme V23_80 --alpha3 0.90|0.85 --stance-shift -0.1|0|0.1 --alpha4 1 --cycles 0|1|2|4|8 --output NEW_DIR --preflight-evidence SAME_SCHEME_PREFLIGHT\n1/2/4 cycles require --prerequisite PREVIOUS_PHASE_PASSED_SESSION\nGUI requires --validated-evidence SAME_SCHEME_HEADLESS_SESSION\nSpace pause/resume; R independent full restart; Esc close.\n";std::exit(0);}
    else throw std::runtime_error("Unknown argument "+a);
  }
  if(o.experiment=="B")ensure(o.cycles==1,"Single-group requires --cycles 1");else o.experiment=o.cycles==0?"A":o.cycles==1?"C":o.cycles==2?"D":o.cycles==4?"E":"F";
  ensure(mode&&o.scheme=="V23_80","Select V23_80 display mode");
  ensure(o.alpha4==1,"J4 trajectory must remain unchanged");ensure(o.alpha3==.85&&o.stance_shift==0,"Fixed V2 amplitudes and coordinated timing only");requested_shift=o.stance_shift;o.parameters=candidate(o.scheme);o.parameters.stance_shift=o.stance_shift;o.lower=o.parameters.lower;
  ensure(!o.output.empty()&&inside_project(o.output)&&!fs::exists(o.output),"New output directory inside delivery package required");
  return o;
}
fs::path startup_file,steady_file;
std::string summary_token(const fs::path& folder,const std::string& key){
  std::ifstream in(folder/"summary.json");ensure(bool(in),"Missing certificate summary");
  const std::string text((std::istreambuf_iterator<char>(in)),{}),needle="\""+key+"\"";
  auto position=text.find(needle);ensure(position!=std::string::npos&&text.find(needle,position+needle.size())==std::string::npos,"Missing or duplicate summary key: "+key);
  position=text.find(':',position+needle.size());ensure(position!=std::string::npos,"Invalid summary key: "+key);++position;
  while(position<text.size()&&std::isspace(static_cast<unsigned char>(text[position])))++position;
  ensure(position<text.size(),"Empty summary field");
  if(text[position]=='"'){const auto end=text.find('"',position+1);ensure(end!=std::string::npos,"Unterminated summary string");return text.substr(position+1,end-position-1);}
  auto end=text.find_first_of(",}",position);ensure(end!=std::string::npos,"Invalid summary scalar");
  while(end>position&&std::isspace(static_cast<unsigned char>(text[end-1])))--end;
  return text.substr(position,end-position);
}
void check_summary_parameters(const fs::path& folder,double alpha3,double alpha4,bool require_pass){
  ensure(summary_token(folder,"model_sha256")==cfg::formal_model_sha,"Summary model identity mismatch");
  ensure(parse_alpha(summary_token(folder,"alpha3"))==alpha3&&parse_alpha(summary_token(folder,"alpha4"))==alpha4,"Summary alpha mismatch");
  ensure(std::stod(summary_token(folder,"stance_shift_s"))==requested_shift,"Summary stance timing mismatch");
  const auto passed=summary_token(folder,"passed");ensure(passed=="true"||passed=="false","Invalid summary passed status");
  ensure(!require_pass||passed=="true","Certificate summary is not passed");
}
void check_certificate(const fs::path& folder,const std::string& experiment,const std::string& binary,bool require_pass,const std::string& expected_scheme,double expected_alpha3,double expected_alpha4){
  ensure(!folder.empty()&&inside_project(folder),"Headless evidence required");
  std::ifstream in(folder/(require_pass?"passed.cert":"observed.cert"));std::string magic,status,ex,scheme_id,model,exe,first,steady,summary,alpha3,alpha4;
  in>>magic>>status>>ex>>scheme_id>>model>>exe>>first>>steady>>summary>>alpha3>>alpha4;
  ensure(bool(in)&&magic=="R4_V23_HEADLESS_1"&&ex==experiment&&scheme_id==expected_scheme,"Wrong joint-role headless certificate");
  ensure(!require_pass||status=="PASS","Previous experiment failed");
  ensure(parse_alpha(alpha3)==expected_alpha3&&parse_alpha(alpha4)==expected_alpha4,"Headless candidate parameter mismatch");
  const auto table_dir=fs::path(ANGLE_PROJECT_ROOT)/"tables"/"S3";
  ensure(model==cfg::formal_model_sha&&exe==binary&&first==file_sha256((table_dir/"startup_cycle.csv").string())&&steady==file_sha256((table_dir/"steady_cycle.csv").string()),"Certificate identity mismatch");
  ensure(summary==file_sha256((folder/"summary.json").string()),"Certificate summary modified");
  check_summary_parameters(folder,expected_alpha3,expected_alpha4,require_pass);
}
void check_preflight(const fs::path& folder,const std::string& scheme,double expected_alpha3,double expected_alpha4){
  ensure(!folder.empty()&&inside_project(folder),"Offline preflight evidence required");
  std::ifstream in(folder/"passed.cert");std::string magic,scheme_id,model,exe,first,steady,summary,alpha3,alpha4;
  in>>magic>>scheme_id>>model>>exe>>first>>steady>>summary>>alpha3>>alpha4;
  ensure(bool(in)&&magic=="R4_V23_PREFLIGHT_1"&&scheme_id==scheme&&model==cfg::formal_model_sha,"No passed joint-role geometry/strict-constraint preflight");
  ensure(parse_alpha(alpha3)==expected_alpha3&&parse_alpha(alpha4)==expected_alpha4,"Preflight candidate parameter mismatch");
  ensure(exe==file_sha256((fs::canonical("/proc/self/exe").parent_path()/"r4_2_preflight").string())&&first==file_sha256(startup_file.string())&&steady==file_sha256(steady_file.string()),"Preflight identity mismatch");
  ensure(summary==file_sha256((folder/"summary.json").string()),"Preflight summary modified");
  check_summary_parameters(folder,expected_alpha3,expected_alpha4,true);
}
template<class Matrix>void matrix_json(std::ostream& out,const Matrix& m){out<<'[';for(std::size_t i=0;i<m.size();++i){if(i)out<<',';array_json(out,m[i]);}out<<']';}
void write_plan(const StudyPlan& plan,const fs::path& out){
  std::ofstream f(out/"reference_plan.json");f<<std::setprecision(17)<<"{\"warmup_s\":3,\"period_s\":8.0,\"cycles\":[";
  for(std::size_t i=0;i<plan.cycles.size();++i){if(i)f<<',';const auto& c=plan.cycles[i];f<<"{\"cycle\":"<<c.number<<",\"kind\":"<<quote(c.startup?"startup":"steady")<<",\"begin_s\":"<<c.begin<<",\"end_s\":"<<c.end<<",\"start_q_ref_rad\":";array_json(f,c.start_ref);f<<",\"end_q_ref_rad\":";array_json(f,c.end_ref);f<<'}';}
  f<<"],\"segments\":[";for(std::size_t i=0;i<plan.segments.size();++i){if(i)f<<',';const auto& s=plan.segments[i];f<<"{\"cycle\":"<<s.cycle<<",\"phase\":"<<quote(s.target.name)<<",\"begin_s\":"<<s.begin<<",\"end_s\":"<<s.end<<",\"q_start_rad\":";array_json(f,s.start);f<<",\"q_goal_rad\":";array_json(f,s.target.q);f<<'}';}
  f<<"],\"channels\":[";for(std::size_t i=0;i<plan.channels.size();++i){if(i)f<<',';const auto& c=plan.channels[i];f<<"{\"cycle\":"<<c.cycle<<",\"half\":"<<c.half<<",\"axis\":"<<c.axis<<",\"kind\":"<<quote(c.kind)<<",\"begin_s\":"<<c.begin<<",\"end_s\":"<<c.end<<",\"q_start_rad\":"<<c.start<<",\"q_goal_rad\":"<<c.goal<<",\"v_peak_rad_s\":"<<c.curve.peak_velocity()[c.axis]<<",\"a_peak_rad_s2\":"<<c.curve.peak_acceleration()[c.axis]<<'}';}f<<"]}\n";
  std::vector<double> times={3,plan.total()};for(const auto& c:plan.channels){times.push_back(c.begin);times.push_back(c.end);}for(const auto& s:plan.segments){times.push_back(s.begin);times.push_back(s.end);}std::sort(times.begin(),times.end());times.erase(std::unique(times.begin(),times.end()),times.end());
  std::ofstream b(out/"reference_boundaries.json");b<<std::setprecision(17)<<'[';bool first=true;
  for(double t:times){if(!first)b<<',';first=false;auto left=plan.sample_side(t,true),right=plan.sample_side(t,false);ensure(left.q==right.q&&left.dq==right.dq&&left.ddq==right.ddq,"Reference discontinuity");
    b<<"{\"time_s\":"<<t<<",\"left_q\":";array_json(b,left.q);b<<",\"right_q\":";array_json(b,right.q);b<<",\"left_dq\":";array_json(b,left.dq);b<<",\"right_dq\":";array_json(b,right.dq);b<<",\"left_ddq\":";array_json(b,left.ddq);b<<",\"right_ddq\":";array_json(b,right.ddq);b<<'}';}b<<"]\n";
}
struct CycleRecord {
  Cycle plan;
  double end_time=0,end_x=0,cumulative=0;
  std::array<double,3> base_start{},base_end{};
  Joints actual_start{},velocity_start{},actual_end{},velocity_end{},max_error{},error2{},settled_error2{},max_speed{},max_acceleration{};
  Reference end_reference;
  std::array<double,4> force_start{},force_end{},max_loaded_excursion{},min_force{};
  std::array<std::array<double,3>,4> feet_end{};
  std::array<unsigned long,16> saturated{};
  FootTracker feet;
  unsigned long samples=0,settled_samples=0;
  double min_z=1e9,max_z=-1e9,max_roll=0,max_pitch=0,max_torque=0;
  bool nominal_complete=false,passed=false;
  std::string reason;
};
void record_sample(CycleRecord& c,const Observation& o,const Reference& ref,const Joints& torque,const std::array<int,16>& saturated,const Stats& global,double t,double dt){
  ++c.samples;
  const bool settled=t>=c.plan.end-.5-1e-10;if(settled)++c.settled_samples;
  for(int k=0;k<16;++k){double e=ref.q[k]-o.q[k];c.max_error[k]=std::max(c.max_error[k],std::abs(e));c.error2[k]+=e*e;if(settled)c.settled_error2[k]+=e*e;c.max_speed[k]=std::max(c.max_speed[k],std::abs(o.dq[k]));c.max_acceleration[k]=std::max(c.max_acceleration[k],std::abs(o.ddq[k]));c.max_torque=std::max(c.max_torque,std::abs(torque[k]));if(saturated[k])++c.saturated[k];}
  c.min_z=std::min(c.min_z,o.base[2]);c.max_z=std::max(c.max_z,o.base[2]);c.max_roll=std::max(c.max_roll,std::abs(o.rpy[0]));c.max_pitch=std::max(c.max_pitch,std::abs(o.rpy[1]));
  for(int leg=0;leg<4;++leg){c.min_force[leg]=std::min(c.min_force[leg],o.force[leg]);if(global.have_anchor[leg]&&o.force[leg]>=5)c.max_loaded_excursion[leg]=std::max(c.max_loaded_excursion[leg],std::hypot(o.feet[leg][0]-global.loaded_anchor[leg][0],o.feet[leg][1]-global.loaded_anchor[leg][1]));}
  (void)dt; // Foot contact tracking is updated exactly once by the caller.
}
void write_cycle(std::ostream& f,const CycleRecord& c){
  Joints rms{},settled{};for(int k=0;k<16;++k){rms[k]=std::sqrt(c.error2[k]/std::max(1UL,c.samples));settled[k]=std::sqrt(c.settled_error2[k]/std::max(1UL,c.settled_samples));}
  f<<std::setprecision(17)<<"{\"cycle\":"<<c.plan.number<<",\"kind\":"<<quote(c.plan.startup?"startup":"steady")<<",\"nominal_complete\":"<<(c.nominal_complete?"true":"false")<<",\"passed\":"<<(c.passed?"true":"false")<<",\"reason\":"<<quote(c.reason)<<",\"start_s\":"<<c.plan.begin<<",\"end_s\":"<<c.end_time<<",\"duration_s\":"<<c.end_time-c.plan.begin<<",\"samples\":"<<c.samples<<",\"settled_samples\":"<<c.settled_samples<<",\"body_start_xyz_m\":";array_json(f,c.base_start);f<<",\"body_end_xyz_m\":";array_json(f,c.base_end);f<<",\"dx_m\":"<<c.base_end[0]-c.base_start[0]<<",\"cumulative_dx_m\":"<<c.cumulative<<",\"mean_speed_m_s\":"<<(c.base_end[0]-c.base_start[0])/std::max(.001,c.end_time-c.plan.begin);
  f<<",\"q_ref_start_rad\":";array_json(f,c.plan.start_ref);f<<",\"q_ref_end_rad\":";array_json(f,c.end_reference.q);f<<",\"dq_ref_end_rad_s\":";array_json(f,c.end_reference.dq);f<<",\"ddq_ref_end_rad_s2\":";array_json(f,c.end_reference.ddq);
  f<<",\"q_start_rad\":";array_json(f,c.actual_start);f<<",\"dq_start_rad_s\":";array_json(f,c.velocity_start);f<<",\"q_end_rad\":";array_json(f,c.actual_end);f<<",\"dq_end_rad_s\":";array_json(f,c.velocity_end);f<<",\"max_error_rad\":";array_json(f,c.max_error);f<<",\"rms_error_rad\":";array_json(f,rms);f<<",\"settled_rms_error_rad\":";array_json(f,settled);f<<",\"max_actual_speed_rad_s\":";array_json(f,c.max_speed);f<<",\"max_actual_acceleration_rad_s2\":";array_json(f,c.max_acceleration);
  f<<",\"force_start_N\":";array_json(f,c.force_start);f<<",\"force_end_N\":";array_json(f,c.force_end);f<<",\"feet_end_xyz_m\":";matrix_json(f,c.feet_end);
  f<<",\"max_air_duration_s\":";array_json(f,c.feet.max_air);f<<",\"max_pair_air_duration_s\":";array_json(f,c.feet.max_both_air);f<<",\"max_bottom_z_m\":";array_json(f,c.feet.bottom_max);f<<",\"max_air_forward_m\":";array_json(f,c.feet.forward_max);f<<",\"touchdown_dx_m\":";array_json(f,c.feet.touch_dx);f<<",\"touchdown_t_s\":";array_json(f,c.feet.touch_t);
  f<<",\"support_min_N\":";array_json(f,c.feet.support_min);f<<",\"support_samples\":";matrix_json(f,c.feet.support);f<<",\"pair_air_samples\":";matrix_json(f,c.feet.samples);
  f<<",\"min_body_z_m\":"<<c.min_z<<",\"max_body_z_m\":"<<c.max_z<<",\"max_roll_rad\":"<<c.max_roll<<",\"max_pitch_rad\":"<<c.max_pitch<<",\"max_torque_nm\":"<<c.max_torque<<",\"saturation_steps\":";array_json(f,c.saturated);f<<",\"max_loaded_excursion_m\":";array_json(f,c.max_loaded_excursion);f<<"}";
}
std::string group(std::size_t within){return within<=2?"FL+RR":within>=4&&within<=6?"FR+RL":"ALL_SUPPORT";}
bool run_session(const RunOptions& o,const mjModel* m,const Mapping& map,const StudyPlan& plan,Viewer* viewer,const fs::path& out,const std::string& binary){
  fs::create_directories(out);write_plan(plan,out);
  if(viewer&&viewer->async_mode)viewer->begin_async_session(out);
  // Exactly one mjData and one home initialization for this entire independent experiment.
  std::unique_ptr<mjData,decltype(&mj_deleteData)> d(mj_makeData(m),mj_deleteData);
  ensure(bool(d),"DATA_ALLOCATION_FAILED");mj_resetDataKeyframe(m,d.get(),map.home);mj_forward(m,d.get());auto* const identity=d.get();
  std::ofstream setup(out/"identity.json");setup<<"{\"model_sha256\":"<<quote(cfg::formal_model_sha)<<",\"experiment\":"<<quote(o.experiment)<<",\"candidate\":"<<quote(profile_name(o.alpha3))<<",\"scheme\":"<<quote(o.scheme)<<",\"alpha3\":"<<o.alpha3<<",\"shape_alpha\":"<<v2_design::shape_alpha<<",\"j4_delay_s\":"<<v2_design::j4_delay<<",\"period_s\":8.0,\"stance_shift_s\":"<<o.stance_shift<<",\"alpha4\":"<<o.alpha4<<",\"lower_duration_s\":"<<o.lower<<",\"binary_sha256\":"<<quote(binary)<<",\"startup_table_sha256\":"<<quote(file_sha256(startup_file.string()))<<",\"steady_table_sha256\":"<<quote(file_sha256(steady_file.string()))<<",\"planned_cycles\":"<<o.cycles<<",\"gui\":"<<(o.gui?"true":"false")<<",\"kp\":120,\"kd\":2.5,\"home_initializations\":1,\"mjdata_allocations\":1,\"state_restores\":0,\"cycle_state_resets\":0}\n";setup.close();
  std::ofstream csv(out/"control.csv"),contacts(out/"contacts.csv"),events(out/"events.csv"),cycle_stream(out/"cycles.jsonl");
  // Read-only telemetry. It neither computes control nor changes mjData.
  std::ofstream diagnostic(out/"diagnostics.csv");diagnostic<<std::setprecision(17)<<"time_s,base_vx_m_s,base_vy_m_s,base_vz_m_s";
  for(const auto* leg:cfg::legs)for(const char* field:{"anchor_valid","anchor_x_m","anchor_y_m","loaded_xy_m","slip_duration_s","sole_tilt_deg","sole_yaw_deg"})diagnostic<<','<<leg<<'_'<<field;
  diagnostic<<'\n';
  for(auto* f:{&csv,&contacts,&events,&cycle_stream})*f<<std::setprecision(17);
  header(csv,map);contacts<<"time_s,geom1,geom2,distance_m,normal_force_N,sole_leg_index,contact_x,contact_y,contact_z\n";events<<"time_s,event,object,value\n";
  ContactRecorder contact_recorder(out,m,map);
  Stats stats;std::vector<CycleRecord> done;std::unique_ptr<CycleRecord> active;Joints raw{},torque{},warm_error2{};std::array<int,16> saturated{};
  std::array<double,4> all_contact_duration{};std::array<unsigned long,4> warm_loaded{};unsigned long warm_samples=0;double warm_max_speed=0;
  Observation obs;Reference last_ref;ReferenceTimeGuard reference_time_guard;std::string phase="SETTLE_HOME",last_phase,reason;int current_cycle=0,integrated=0,completed=0;std::size_t previous_segment=std::size_t(-1);
  const double dt=m->opt.timestep,total=o.experiment=="A"?3:plan.total();const int steps=std::llround(total/dt);double next_draw=0,pause_time=0,origin_x=0;bool have_origin=false;
  GuiScheduler scheduler(o.render_fps,o.render_schedule=="legacy");
  const auto wall0=std::chrono::steady_clock::now();auto wall=[&](){return std::chrono::duration<double>(std::chrono::steady_clock::now()-wall0).count();};
  double draw_seconds=0,paused_draw_seconds=0,control_log_seconds=0,physics_seconds=0,sleep_seconds=0;
  unsigned long draw_calls=0,paused_draw_calls=0;double copy_forward_seconds=0,pd_reference_seconds=0,forward_observe_seconds=0,extra_poll_seconds=0;
  LogProfile logs;log_profile=&logs;std::vector<FrameTimes> frame_times;std::vector<double> render_wall;std::vector<double> cycle_wall;
  std::unique_ptr<mjData,decltype(&mj_deleteData)> render_data(viewer?mj_makeData(m):nullptr,mj_deleteData);
  std::ofstream frames(out/"frames.csv");frames<<std::setprecision(17)<<"sim_s,active_wall_s,copy_forward_s,setup_s,scene_update_s,style_s,render_s,overlay_s,swap_s,poll_s,total_call_s,paused\n";
  auto render=[&](const std::string& text,double time,bool is_paused){
    const double begin=wall();mj_copyData(render_data.get(),m,d.get());mj_forward(m,render_data.get());const double copy_s=wall()-begin;
    std::ostringstream perf;const double active=wall()-pause_time;perf<<text<<"\nGUI OPT | max "<<o.render_fps<<" FPS | HUD="<<(o.fast_hud?"BATCH":"LEGACY")<<" | target="<<o.playback_speed<<"x | VSync="<<o.vsync<<" | "<<o.render_schedule<<" | speed="<<std::fixed<<std::setprecision(3)<<integrated*dt/std::max(.001,active)<<"x | snapshot FPS="<<draw_calls/std::max(.001,active);
    auto ft=viewer->draw(m,render_data.get(),map,"ClimbRobot R4_2 | Diagonal Pair",phase,time,perf.str());const double elapsed=wall()-begin;
    frames<<time<<','<<active<<','<<copy_s<<','<<ft.setup<<','<<ft.scene<<','<<ft.style<<','<<ft.render<<','<<ft.overlay<<','<<ft.swap<<','<<ft.poll<<','<<elapsed<<','<<is_paused<<'\n';
    if(is_paused){paused_draw_seconds+=elapsed;++paused_draw_calls;}else{draw_seconds+=elapsed;copy_forward_seconds+=copy_s;++draw_calls;frame_times.push_back(ft);render_wall.push_back(active);}
  };
  auto progress=[&](){std::ofstream f(out/"gui_progress.tmp");f<<std::setprecision(17)<<"{\"sim_time_s\":"<<integrated*dt<<",\"loop_wall_s\":"<<wall()<<",\"pause_s\":"<<pause_time<<"}\n";f.close();fs::rename(out/"gui_progress.tmp",out/"gui_progress.json");};
  auto finish=[&](const Observation& end,double t,bool nominal,const std::string& failure){
    ensure(bool(active),"Missing active cycle");auto& c=*active;c.end_time=t;c.base_end=end.base;c.actual_end=end.q;c.velocity_end=end.dq;c.force_end=end.force;c.feet_end=end.feet;c.end_reference=plan.sample(t);c.nominal_complete=nominal;c.cumulative=end.base[0]-origin_x;c.reason=failure;
    if(nominal&&c.reason.empty()){
      if(o.experiment=="B"){
        if(!c.feet.landed(0))c.reason="SINGLE_GROUP_AIR_FORWARD_CONTACT_GATE";
        if(c.feet.max_both_air[0]<.15||c.feet.max_air[0]<.15||c.feet.max_air[3]<.15||c.feet.confirm[0]<.05||c.feet.confirm[3]<.05||c.feet.touch_t[0]<0||c.feet.touch_t[3]<0)c.reason="LIFT_RETURN_AIR_CONTACT_GATE";
        for(int leg:{1,2})if(!c.feet.samples[0][leg]||double(c.feet.support[0][leg])/c.feet.samples[0][leg]<.95)c.reason="LIFT_RETURN_SUPPORT_GATE";
      }else if(!c.feet.complete())c.reason="CYCLE_AIR_LANDING_SUPPORT_GATE";
      if(o.experiment!="B"&&c.reason.empty()&&c.base_end[0]-c.base_start[0]<.005)c.reason="CYCLE_FORWARD_BELOW_5MM";
      if(c.reason.empty()&&c.settled_samples<499)c.reason="MISSING_SETTLED_WINDOW";
      for(int k=0;k<16&&c.reason.empty();++k)if(std::sqrt(c.settled_error2[k]/std::max(1UL,c.settled_samples))>cfg::b_final_error)c.reason="CYCLE_SETTLED_TRACKING_"+map.name[k];
      for(int leg=0;leg<4&&c.reason.empty();++leg)if(all_contact_duration[leg]<.05||end.force[leg]<5)c.reason="CYCLE_END_CONTACT_"+std::string(cfg::legs[leg]);
    }
    c.passed=nominal&&c.reason.empty();if(c.passed)++completed;const auto cycle_log_begin=ProfileClock::now();write_cycle(cycle_stream,c);cycle_stream<<'\n';cycle_stream.flush();logs.cycle_csv+=profile_seconds(cycle_log_begin);cycle_wall.push_back(wall()-pause_time);bool ok=c.passed;std::string failure_out=c.reason;
    std::cout<<"cycle="<<c.plan.number<<" kind="<<(c.plan.startup?"startup":"steady")<<" dx_mm="<<(end.base[0]-c.base_start[0])*1000<<" passed="<<ok<<" end_s="<<t<<" reason="<<failure_out<<std::endl;
    done.push_back(c);active.reset();return std::make_pair(ok,failure_out);
  };
  auto inspect=[&](double t){
    ensure(d.get()==identity,"MJDATA_IDENTITY_CHANGED");
    ensure(obs.stop_reason.empty(),obs.stop_reason);
    ensure(stats.max_drop<=cfg::b_max_drop&&.176-obs.base[2]<=cfg::b_max_drop,"BASE_DROP_30MM");
    ensure(std::abs(obs.rpy[0])<=cfg::b_max_tilt&&std::abs(obs.rpy[1])<=cfg::b_max_tilt,"BASE_TILT_5DEG");
    ensure(stats.slip_events==0,"SUSTAINED_LOADED_SLIP");
    for(int leg=0;leg<4;++leg)ensure(stats.max_slip[leg]<=cfg::a_max_loaded_excursion,"LOADED_EXCURSION_10MM");
    for(int k=0;k<16;++k){ensure(std::abs(last_ref.q[k]-obs.q[k])<=cfg::b_max_error,"TRACKING_ERROR_5DEG_"+map.name[k]);ensure(obs.q[k]>=map.limits.minimum[k]-rad(5)&&obs.q[k]<=map.limits.maximum[k]+rad(5),"ACTUAL_JOINT_LIMIT");}
    (void)t;
  };
  auto check_warmup=[&](){ensure(warm_samples==500,"WARMUP_SAMPLES");for(int k=0;k<16;++k)ensure(std::sqrt(warm_error2[k]/warm_samples)<=cfg::a_settled_rms_error,"WARMUP_TRACKING");ensure(warm_max_speed<=cfg::a_settled_max_speed,"WARMUP_SPEED");for(int leg=0;leg<4;++leg)ensure(double(warm_loaded[leg])/warm_samples>=cfg::a_min_loaded_fraction,"WARMUP_SUPPORT");};
  auto status=[&](){std::ostringstream s;s<<std::fixed<<std::setprecision(3)
    <<"ClimbRobot R4_2 | Diagonal Pair (Based on R4 V2.3 FastCycle 8s) "<<profile_name(o.alpha3)<<" | J3="<<20*o.alpha3<<" deg | shape="<<v2_design::shape_alpha<<" | J4 delay="<<v2_design::j4_delay<<"s"
    <<" | J1/J2/J4=20/35/35 deg | period=8.0s\n"
    <<"cycle "<<current_cycle<<'/'<<o.cycles<<" | "<<(current_cycle==0?"ALL_SUPPORT":group(plan.segments[plan.index(std::min(integrated*dt,total))].within))
    <<" | "<<plan.channel_state(integrated*dt)<<"\n"
    <<"sim="<<integrated*dt<<"s | cumulative dX="<<(have_origin?(d->qpos[0]-origin_x)*1000:0)
    <<" mm | current Vx="<<d->qvel[0]*1000<<" mm/s";
    s<<" | last actual period="<<(done.empty()?0:done.back().end_time-done.back().plan.begin)<<"s";
    return s.str();};
  try{
    for(int step=0;step<steps;++step){
      const double t=step*dt;
      if(viewer){
        if(viewer->closed()){reason="USER_CLOSED";break;}
        if(viewer->replay){reason="USER_REPLAY";break;}
        if(viewer->paused){double before=wall();while(viewer->paused&&!viewer->replay&&!viewer->closed()){render("PAUSED | "+status(),t,true);std::this_thread::sleep_for(std::chrono::milliseconds(32));}pause_time+=wall()-before;
          if(viewer->replay){reason="USER_REPLAY";break;}if(viewer->closed()){reason="USER_CLOSED";break;}}
      }
      const double control_begin=wall();const double pd_begin=wall();
      reference_time_guard.check(t);last_ref=plan.sample(t);
      std::size_t segment=std::size_t(-1);std::string kind="warmup",active_group="ALL_SUPPORT";
      if(t>=3){segment=plan.index(t);const auto& sg=plan.segments[segment];phase=sg.target.name;current_cycle=sg.cycle;kind=o.experiment=="B"?"single_group":current_cycle==1?"startup":"steady";active_group=group(sg.within);}else phase="SETTLE_HOME";
      const auto q=map.positions(d.get()),dq=map.velocities(d.get());
      for(int k=0;k<16;++k){raw[k]=cfg::kp*(last_ref.q[k]-q[k])-cfg::kd*dq[k];ensure(std::isfinite(raw[k]),"NONFINITE_PD");int a=map.actuator[k];torque[k]=std::clamp(raw[k],m->actuator_ctrlrange[2*a],m->actuator_ctrlrange[2*a+1]);d->ctrl[a]=torque[k];++stats.pd_updates[k];saturated[k]=raw[k]!=torque[k];if(saturated[k]){++stats.saturated_steps[k];stats.saturation_duration[k]+=dt;}else stats.saturation_duration[k]=0;stats.max_saturation_duration[k]=std::max(stats.max_saturation_duration[k],stats.saturation_duration[k]);stats.max_torque=std::max(stats.max_torque,std::abs(torque[k]));ensure(stats.saturation_duration[k]<cfg::sustained_saturation,"SUSTAINED_SATURATION");}
      pd_reference_seconds+=wall()-pd_begin;const double obs_begin=wall(),io_before=logs.total();
      mj_forward(m,d.get());obs=observe(m,d.get(),map,stats,events,contacts,t,dt,.176,total);
      forward_observe_seconds+=wall()-obs_begin-(logs.total()-io_before);
      const auto row_begin=ProfileClock::now();row(csv,t,d->time,phase,last_ref,obs,raw,torque,saturated,d.get(),current_cycle,kind,active_group);logs.control_csv+=profile_seconds(row_begin);++stats.samples;
      diagnostic<<t<<','<<d->qvel[0]<<','<<d->qvel[1]<<','<<d->qvel[2];
      for(int leg=0;leg<4;++leg){const auto* rotation=d->geom_xmat+9*map.sole[leg];diagnostic<<','<<stats.have_anchor[leg]<<','<<stats.loaded_anchor[leg][0]<<','<<stats.loaded_anchor[leg][1]<<','<<(stats.have_anchor[leg]?std::hypot(obs.feet[leg][0]-stats.loaded_anchor[leg][0],obs.feet[leg][1]-stats.loaded_anchor[leg][1]):0)<<','<<stats.slip_duration[leg]<<','<<std::acos(std::clamp(double(rotation[8]),-1.,1.))/rad(1)<<','<<std::atan2(rotation[3],rotation[0])/rad(1);}
      diagnostic<<'\n';
      contact_recorder.record(t,m,d.get(),map);
      for(int leg=0;leg<4;++leg)all_contact_duration[leg]=obs.force[leg]>=5?all_contact_duration[leg]+dt:0;
      for(int k=0;k<16;++k){const double e=last_ref.q[k]-obs.q[k];stats.max_error[k]=std::max(stats.max_error[k],std::abs(e));stats.sum_error2[k]+=e*e;stats.max_speed[k]=std::max(stats.max_speed[k],std::abs(obs.dq[k]));}
      inspect(t);
      if(t>=2.5&&t<3){++warm_samples;for(int k=0;k<16;++k){const double e=last_ref.q[k]-obs.q[k];warm_error2[k]+=e*e;warm_max_speed=std::max(warm_max_speed,std::abs(obs.dq[k]));}for(int leg=0;leg<4;++leg)if(obs.force[leg]>=cfg::support_force)++warm_loaded[leg];}
      if(segment!=previous_segment&&segment!=std::size_t(-1)){
        if(previous_segment!=std::size_t(-1)){
          const auto& before=plan.segments[previous_segment];
          if(before.within==2||before.within==6){
            const int pair=before.within==2?0:1;ensure(bool(active),"Missing contact record");if(o.experiment=="B")ensure(active->feet.max_both_air[0]>=.15&&active->feet.confirm[0]>=.05&&active->feet.confirm[3]>=.05&&active->feet.touch_t[0]>=0&&active->feet.touch_t[3]>=0,"LIFT_RETURN_TOUCHDOWN_NOT_CONFIRMED");else ensure(active->feet.landed(pair),"TOUCHDOWN_NOT_CONFIRMED_AT_LOWER_END_"+std::to_string(pair));
            const int first=pair==0?0:1,second=pair==0?3:2;ensure(obs.force[first]>=5&&obs.force[second]>=5,"TOUCHDOWN_CONTACT_LOST_AT_BOUNDARY");event(events,t,"touchdown_gate_passed",pair==0?"FL_RR":"FR_RL",0);
          }
          if(before.cycle!=plan.segments[segment].cycle){auto result=finish(obs,t,true,"");ensure(result.first,result.second);event(events,t,"cycle_boundary_same_mjdata","reference_continuous",before.cycle);}
        }
        if(plan.segments[segment].within==0||plan.segments[segment].within==4)for(int leg=0;leg<4;++leg)ensure(all_contact_duration[leg]>=.05&&obs.force[leg]>=5,"PRE_LIFT_ALL_FOOT_CONTACT_GATE");
        if(!active){
          if(!have_origin){check_warmup();origin_x=obs.base[0];have_origin=true;}
          active=std::make_unique<CycleRecord>();active->plan=plan.cycles[current_cycle-1];active->base_start=obs.base;active->actual_start=obs.q;active->velocity_start=obs.dq;active->force_start=obs.force;active->feet.origin=obs.feet;active->min_force.fill(1e9);
          event(events,t,"cycle_begin",current_cycle==1?"startup":"steady",current_cycle);
        }
        previous_segment=segment;
      }
      if(phase!=last_phase||segment!=std::size_t(-1)&&std::abs(t-plan.segments[segment].begin)<1e-10){std::cout<<"cycle="<<current_cycle<<" phase="<<phase<<" t="<<t<<std::endl;last_phase=phase;}
      if(active){
        // Record only observations; no mjData or physical state is reset at cycle boundaries.
        record_sample(*active,obs,last_ref,torque,saturated,stats,t,dt);
        // record_sample handles joint/body statistics; actual-phase foot data is tracked once here.
        active->feet.update(obs,dt,t,phase);
      }
      control_log_seconds+=wall()-control_begin;const double physics_begin=wall();
      mj_step(m,d.get());++integrated;
      for(int k=0;k<m->nq;++k)ensure(std::isfinite(d->qpos[k]),"POST_STEP_NONFINITE_QPOS");for(int k=0;k<m->nv;++k)ensure(std::isfinite(d->qvel[k]),"POST_STEP_NONFINITE_QVEL");
      for(int w=0;w<mjNWARNING;++w)ensure(d->warning[w].number==0,"POST_STEP_MUJOCO_WARNING");
      physics_seconds+=wall()-physics_begin;
      if(viewer){
        const double sim=integrated*dt,target_wall=sim/o.playback_speed;double active_time=wall()-pause_time;
        if(o.render_schedule=="realtime"&&target_wall>active_time){const double begin=wall();std::this_thread::sleep_for(std::chrono::duration<double>(target_wall-active_time));sleep_seconds+=wall()-begin;active_time=wall()-pause_time;}
        if(viewer->async_mode?scheduler.snapshot_due(active_time):scheduler.due(o.render_schedule=="legacy"?t:target_wall,active_time)){
          if(o.render_schedule=="legacy"){const double delay=t+pause_time-wall();if(delay>0){const double begin=wall();std::this_thread::sleep_for(std::chrono::duration<double>(delay));sleep_seconds+=wall()-begin;}}
          render(status(),sim,false);
        }else if(step%20==0&&!viewer->async_mode){const double begin=wall();glfwPollEvents();extra_poll_seconds+=wall()-begin;}
        if(step%100==0)progress();
      }


    }
    mj_forward(m,d.get());auto scratch=stats;obs=observe(m,d.get(),map,scratch,events,contacts,integrated*dt,0,.176,total);last_ref=plan.sample(integrated*dt);inspect(integrated*dt);
    if(reason.empty()&&o.experiment=="A")check_warmup();
    if(reason.empty()&&active){auto result=finish(obs,integrated*dt,integrated==steps,"");if(!result.first)reason=result.second;}
  }catch(const std::exception& e){reason=e.what();event(events,integrated*dt,"STOP",reason,0);}
  if(active){try{finish(obs,integrated*dt,false,reason.empty()?"INCOMPLETE":reason);}catch(...){}}
  const bool passed=reason.empty()&&completed==o.cycles&&integrated==steps;
  std::ofstream cycles(out/"cycles.json");cycles<<'[';for(std::size_t i=0;i<done.size();++i){if(i)cycles<<',';write_cycle(cycles,done[i]);}cycles<<"]\n";cycles.close();
  Joints rms{};for(int k=0;k<16;++k)rms[k]=std::sqrt(stats.sum_error2[k]/std::max(1UL,stats.samples));
  std::ofstream summary(out/"summary.json");summary<<std::setprecision(17)<<"{\"passed\":"<<(passed?"true":"false")<<",\"model_sha256\":"<<quote(cfg::formal_model_sha)<<",\"experiment\":"<<quote(o.experiment)<<",\"candidate\":"<<quote(profile_name(o.alpha3))<<",\"scheme\":"<<quote(o.scheme)<<",\"alpha3\":"<<o.alpha3<<",\"shape_alpha\":"<<v2_design::shape_alpha<<",\"j4_delay_s\":"<<v2_design::j4_delay<<",\"period_s\":8.0,\"stance_shift_s\":"<<o.stance_shift<<",\"alpha4\":"<<o.alpha4<<",\"lower_duration_s\":"<<o.lower<<",\"requested_blocks\":"<<o.cycles<<",\"completed_blocks\":"<<completed<<",\"reason\":"<<quote(reason)<<",\"last_phase\":"<<quote(phase)<<",\"sim_time_s\":"<<integrated*dt<<",\"wall_time_s\":"<<wall()<<",\"integrated_steps\":"<<integrated<<",\"logged_rows\":"<<stats.samples<<",\"mjdata_allocations\":1,\"home_initializations\":1,\"cycle_state_resets\":0,\"model_loads_per_process\":1,\"pd_updates\":";array_json(summary,stats.pd_updates);summary<<",\"max_error_rad\":";array_json(summary,stats.max_error);summary<<",\"rms_error_rad\":";array_json(summary,rms);summary<<",\"max_actual_speed_rad_s\":";array_json(summary,stats.max_speed);summary<<",\"max_torque_nm\":"<<stats.max_torque<<",\"saturation_steps\":";array_json(summary,stats.saturated_steps);summary<<",\"max_saturation_duration_s\":";array_json(summary,stats.max_saturation_duration);summary<<",\"max_drop_m\":"<<stats.max_drop<<",\"max_roll_rad\":"<<stats.max_roll<<",\"max_pitch_rad\":"<<stats.max_pitch<<",\"max_loaded_excursion_m\":";array_json(summary,stats.max_slip);summary<<",\"slip_events\":"<<stats.slip_events<<",\"collision_events\":"<<stats.collision_events<<",\"body_dx_m\":"<<(have_origin?obs.base[0]-origin_x:0)<<",\"motion_time_s\":"<<std::max(0.,integrated*dt-3)<<",\"average_speed_m_s\":"<<(have_origin?(obs.base[0]-origin_x)/std::max(.001,integrated*dt-3):0)<<",\"mode\":"<<quote(o.gui?"gui":"headless")<<"}\n";summary.close();
  {const double elapsed=wall(),active=elapsed-pause_time;
    std::ofstream timing(out/"timing.json");timing<<std::setprecision(17)<<"{\"clock\":\"steady_clock\",\"render_fps_limit\":"<<o.render_fps<<",\"vsync\":"<<o.vsync<<",\"schedule\":"<<quote(o.render_schedule)<<",\"sim_time_s\":"<<integrated*dt<<",\"loop_wall_s\":"<<elapsed<<",\"pause_s\":"<<pause_time<<",\"active_wall_s\":"<<active<<",\"sim_per_active_wall\":"<<integrated*dt/std::max(1e-9,active)<<",\"draw_calls\":"<<draw_calls<<",\"actual_fps\":"<<draw_calls/std::max(1e-9,active)<<",\"draw_s\":"<<draw_seconds<<",\"paused_draw_calls\":"<<paused_draw_calls<<",\"paused_draw_s\":"<<paused_draw_seconds<<",\"render_copy_forward_s\":"<<copy_forward_seconds<<",\"pd_reference_s\":"<<pd_reference_seconds<<",\"forward_observe_without_csv_s\":"<<forward_observe_seconds<<",\"control_observe_log_s\":"<<control_log_seconds<<",\"control_bookkeeping_without_csv_s\":"<<control_log_seconds-pd_reference_seconds-forward_observe_seconds-logs.total()<<",\"csv_control_s\":"<<logs.control_csv<<",\"csv_contacts_s\":"<<logs.contact_csv<<",\"csv_events_s\":"<<logs.event_csv<<",\"csv_cycles_s\":"<<logs.cycle_csv<<",\"csv_total_s\":"<<logs.total()<<",\"step_and_postcheck_s\":"<<physics_seconds<<",\"extra_poll_s\":"<<extra_poll_seconds<<",\"pacing_sleep_s\":"<<sleep_seconds<<",\"cycle_active_wall_s\":";array_json(timing,cycle_wall);timing<<",\"frame_parts\":{";
    const std::array<const char*,7> keys={"setup","scene_update","style","render","overlay","swap","poll"};
    for(int part=0;part<7;++part){std::vector<double> vals;for(auto ft:frame_times){const std::array<double,7> x={ft.setup,ft.scene,ft.style,ft.render,ft.overlay,ft.swap,ft.poll};vals.push_back(x[part]);}std::sort(vals.begin(),vals.end());double total=0;for(double x:vals)total+=x;if(part)timing<<',';timing<<quote(keys[part])<<":{\"total_s\":"<<total<<",\"mean_s\":"<<(vals.empty()?0:total/vals.size())<<",\"p50_s\":"<<(vals.empty()?0:vals[vals.size()/2])<<",\"p95_s\":"<<(vals.empty()?0:vals[std::min(vals.size()-1,std::size_t(vals.size()*.95))])<<",\"max_s\":"<<(vals.empty()?0:vals.back())<<'}';}
    timing<<"},\"hud\":"<<quote(o.fast_hud?"fast":"legacy")<<",\"playback_speed_target\":"<<o.playback_speed<<",\"completion_screen_excluded\":true}\n";if(viewer)progress();}
  diagnostic.flush();csv.flush();contacts.flush();events.flush();cycle_stream.flush();ensure(bool(csv)&&bool(contacts)&&bool(events)&&bool(cycle_stream),"LOG_WRITE_FAILED");
  if(!passed){std::ofstream fault(out/"fault_state.json");fault<<"{\"qpos\":";std::vector<double> q(d->qpos,d->qpos+m->nq);array_json(fault,q);fault<<",\"qvel\":";q.assign(d->qvel,d->qvel+m->nv);array_json(fault,q);fault<<",\"ctrl\":";q.assign(d->ctrl,d->ctrl+m->nu);array_json(fault,q);fault<<",\"model_time_s\":"<<d->time<<"}\n";}
  if(!o.gui&&reason!="USER_CLOSED"&&reason!="USER_REPLAY"){
    auto certificate=[&](const fs::path& path){std::ofstream cert(path);cert<<"R4_V23_HEADLESS_1\n"<<(passed?"PASS":"FAIL")<<'\n'<<o.experiment<<'\n'<<o.scheme<<'\n'<<cfg::formal_model_sha<<'\n'<<binary<<'\n'<<file_sha256(startup_file.string())<<'\n'<<file_sha256(steady_file.string())<<'\n'<<file_sha256((out/"summary.json").string())<<'\n'<<o.alpha3<<'\n'<<o.alpha4<<'\n';};
    certificate(out/"observed.cert");if(passed)certificate(out/"passed.cert");
  }
  std::cout<<(passed?"PASS":"FAIL")<<" cycles="<<completed<<'/'<<o.cycles<<" sim_s="<<integrated*dt<<" reason="<<reason<<std::endl;
  if(viewer&&viewer->async_mode)viewer->end_async_session(integrated*dt,wall(),pause_time);
  if(viewer&&!o.exit_on_complete&&!viewer->replay)while(!viewer->closed()&&!viewer->replay){viewer->draw(m,d.get(),map,"ClimbRobot R4_2 | Diagonal Pair",passed?"COMPLETE":"STOPPED",integrated*dt,status()+" | "+(passed?"PASS":"FAIL")+": R independent replay | Esc close");std::this_thread::sleep_for(std::chrono::milliseconds(100));}
  return passed;
}
} // namespace
int main(int argc,char** argv){
  fs::path output;
  try{
    auto o=parse_options(argc,argv);startup_file=fs::path(ANGLE_PROJECT_ROOT)/"tables"/"S3"/"startup_cycle.csv";steady_file=startup_file.parent_path()/"steady_cycle.csv";output=o.output;fs::create_directories(output);const auto binary=file_sha256("/proc/self/exe");
    ensure(file_sha256(ANGLE_DEFAULT_MODEL)==cfg::formal_model_sha,"Formal model SHA mismatch");
    check_preflight(o.preflight,o.scheme,o.alpha3,o.alpha4);
    
    if(o.experiment=="B")check_certificate(o.prerequisite,"A",binary,true,o.scheme,o.alpha3,o.alpha4);
    if(o.experiment=="C")check_certificate(o.prerequisite,"B",binary,true,o.scheme,o.alpha3,o.alpha4);
    if(o.cycles>1)check_certificate(o.prerequisite,std::string(1,char(o.experiment[0]-1)),binary,true,o.scheme,o.alpha3,o.alpha4);
    if(o.gui)check_certificate(o.validated,o.experiment,binary,true,o.scheme,o.alpha3,o.alpha4);
    char error[2048]{};std::unique_ptr<mjModel,decltype(&mj_deleteModel)> m(mj_loadXML(ANGLE_DEFAULT_MODEL,nullptr,error,sizeof(error)),mj_deleteModel);ensure(bool(m),error);
    Mapping map(m.get());map.write(output/"mapping.json",m.get());const StudyPlan plan(read_table(startup_file),read_table(steady_file),std::max(1,o.cycles),map.limits,o.parameters,o.experiment=="B",o.alpha3,o.alpha4);
    std::unique_ptr<Viewer> viewer;if(o.gui){viewer=std::make_unique<Viewer>(m.get(),o.vsync,o.fast_hud);viewer->paused=o.paused;}
    if(viewer){
      using GetString=const unsigned char*(*)(unsigned);auto fn=reinterpret_cast<GetString>(glfwGetProcAddress("glGetString"));std::ofstream gfx(output/"graphics_identity.json");gfx<<"{\"glfw_version\":"<<quote(glfwGetVersionString());
      for(auto key:std::array<std::pair<const char*,unsigned>,3>{{{"vendor",0x1F00},{"renderer",0x1F01},{"version",0x1F02}}}){const auto* v=fn?fn(key.second):nullptr;gfx<<','<<quote(key.first)<<':'<<quote(v?reinterpret_cast<const char*>(v):"unavailable");}gfx<<"}\n";
    }
    bool pass=false;int replay=0;
    auto simulate=[&](){do{if(viewer)viewer->replay=false;pass=run_session(o,m.get(),map,plan,viewer.get(),output/("session_"+std::to_string(++replay)),binary);}while(viewer&&viewer->replay&&!viewer->closed());};
    if(viewer&&o.threaded_gui){viewer->async_mode=true;auto job=std::async(std::launch::async,simulate);while(job.wait_for(std::chrono::milliseconds(0))!=std::future_status::ready)viewer->present_async(m.get(),map,o.render_fps);job.get();if(!viewer->closed())viewer->present_async(m.get(),map,o.render_fps);}
    else simulate();
    return pass?0:1;
  }catch(const std::exception& e){std::cerr<<"FATAL "<<e.what()<<'\n';if(!output.empty()&&fs::exists(output))std::ofstream(output/"fatal.json")<<"{\"reason\":"<<quote(e.what())<<"}\n";return 2;}
}

