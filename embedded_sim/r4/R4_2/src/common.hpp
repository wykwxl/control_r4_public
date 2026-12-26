// 功能与用途：提供R4_2离线规划和仿真共用的模型、配置、日志及界面基础类型。
#pragma once
#include "angle_v1/config.hpp"
#include "runtime_paths.hpp"
#include "angle_v1/sha256.hpp"
#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>
#include <atomic>
#include <mutex>
#include <future>
#include "fast_hud.hpp"

namespace fs = std::filesystem;
using namespace angle_v1;
namespace cfg = angle_v1::config;
namespace {
std::string quote(const std::string& text) {
  std::string out = "\"";
  for (char c : text) { if (c == '\\' || c == '"') out += '\\'; if (c == '\n') out += "\\n"; else out += c; }
  return out + '"';
}
template<class T> void array_json(std::ostream& out, const T& values) {
  out << '['; bool first = true;
  for (const auto& value : values) { if (!first) out << ','; first = false;
    if constexpr(std::is_floating_point_v<std::decay_t<decltype(value)>>) { if(!std::isfinite(value))out<<"null";else out<<value; }
    else out<<value;
  }
  out << ']';
}
void ensure(bool condition, const std::string& why) { if (!condition) throw std::runtime_error(why); }
bool inside_project(const fs::path& p) {
  const auto root = fs::weakly_canonical(r4runtime::workspace()).string() + "/";
  return fs::weakly_canonical(p).string().rfind(root, 0) == 0;
}
struct Mapping {
  std::array<std::string, axes> name;
  std::array<int, axes> joint{}, qpos{}, dof{}, actuator{};
  std::array<int, 4> site{}, sole{}, weld{}, foot_body{};
  Limits limits;
  int base = -1, free_joint = -1, floor = -1, home = -1;
  explicit Mapping(const mjModel* m) {
    auto id = [&](int type, const std::string& name) { const int i=mj_name2id(m,type,name.c_str()); ensure(i>=0,"Missing object: "+name); return i; };
    ensure(m->nq==23 && m->nv==22 && m->nu==16 && m->njnt==17 && m->neq==4 && m->na==0, "Unexpected model dimensions");
    base=id(mjOBJ_BODY,"base"); free_joint=id(mjOBJ_JOINT,"base_free"); floor=id(mjOBJ_GEOM,"floor"); home=id(mjOBJ_KEY,"home");
    ensure(m->jnt_type[free_joint]==mjJNT_FREE && m->jnt_qposadr[free_joint]==0 && m->jnt_dofadr[free_joint]==0,"Free base mapping mismatch");
    ensure(std::abs(m->opt.timestep-0.001)<1e-15 && m->opt.gravity[0]==0 && m->opt.gravity[1]==0 && m->opt.gravity[2]==-9.81,"Formal timestep/gravity mismatch");
    std::set<int> used;
    for(int s=0;s<4;++s) {
      const std::string p=cfg::legs[s]; site[s]=id(mjOBJ_SITE,p+"_sole"); sole[s]=id(mjOBJ_GEOM,p+"_sole_contact");
      foot_body[s]=id(mjOBJ_BODY,p+"_foot"); weld[s]=id(mjOBJ_EQUALITY,p+"_suction_weld");
      ensure(!m->eq_active0[weld[s]],"Formal suction default must be inactive");
      for(int j=0;j<4;++j) {
        const int k=4*s+j; name[k]=p+"_j"+std::to_string(j+1);
        joint[k]=id(mjOBJ_JOINT,name[k]); actuator[k]=id(mjOBJ_ACTUATOR,name[k]+"_drive");
        qpos[k]=m->jnt_qposadr[joint[k]]; dof[k]=m->jnt_dofadr[joint[k]];
        const int a=actuator[k], z=joint[k];
        ensure(used.insert(a).second,"Actuator duplicated");
        ensure(z==k+1 && qpos[k]==k+7 && dof[k]==k+6 && a==k,"Formal joint order mismatch");
        ensure(m->jnt_type[z]==mjJNT_HINGE && m->jnt_limited[z],"Expected limited hinge");
        ensure(m->actuator_trntype[a]==mjTRN_JOINT && m->actuator_trnid[2*a]==z && m->actuator_trnid[2*a+1]==-1,"Actuator transmission mismatch");
        ensure(m->actuator_dyntype[a]==mjDYN_NONE && m->actuator_gaintype[a]==mjGAIN_FIXED && m->actuator_biastype[a]==mjBIAS_NONE && m->actuator_gainprm[a*mjNGAIN]==1,"Expected direct motor torque actuator");
        for(int c=0;c<6;++c) ensure(m->actuator_gear[6*a+c]==(c==0?1:0),"Actuator gear mismatch");
        for(int c=0;c<3;++c) ensure(m->jnt_axis[3*z+c]==((j%2==0?c==2:c==0)?1:0),"Joint axis mismatch");
        ensure(m->actuator_ctrllimited[a] && m->actuator_ctrlrange[2*a]==-20 && m->actuator_ctrlrange[2*a+1]==20,"Expected formal torque20 ctrl range");
        ensure(m->actuator_forcelimited[a] && m->actuator_forcerange[2*a]==-31.7 && m->actuator_forcerange[2*a+1]==31.7,"Motor force range mismatch");
        limits.minimum[k]=m->jnt_range[2*z]; limits.maximum[k]=m->jnt_range[2*z+1];
        const double extent=rad(j==1?70:90);
        ensure(std::abs(limits.minimum[k]+extent)<1e-12 && std::abs(limits.maximum[k]-extent)<1e-12,"Joint range mismatch");
        limits.velocity[k]=cfg::historical_vmax; limits.acceleration[k]=cfg::historical_amax;
      }
    }
  }
  Joints positions(const mjData* d) const { Joints q{}; for(std::size_t i=0;i<axes;++i) q[i]=d->qpos[qpos[i]]; return q; }
  Joints velocities(const mjData* d) const { Joints q{}; for(std::size_t i=0;i<axes;++i) q[i]=d->qvel[dof[i]]; return q; }
  void write(const fs::path& file, const mjModel* m) const {
    std::ofstream out(file); out<<std::setprecision(17)<<"{\"passed\":true,\"axes\":16,\"nq\":23,\"nv\":22,\"nu\":16,\"joints\":[";
    for(std::size_t i=0;i<axes;++i) {
      if(i)out<<',';
      out<<"{\"name\":"<<quote(name[i])<<",\"joint_id\":"<<joint[i]<<",\"qpos_address\":"<<qpos[i]
          <<",\"dof_address\":"<<dof[i]<<",\"actuator_id\":"<<actuator[i]<<",\"actuator_name\":"<<quote(name[i]+"_drive")
          <<",\"transmission_joint_id\":"<<m->actuator_trnid[2*actuator[i]]<<",\"gear\":1,\"axis\":[";
      for(int c=0;c<3;++c){if(c)out<<',';out<<m->jnt_axis[3*joint[i]+c];}
      out<<"],\"minimum_rad\":"<<limits.minimum[i]<<",\"maximum_rad\":"<<limits.maximum[i]<<",\"ctrl_min_nm\":-20,\"ctrl_max_nm\":20}";
    }
    out<<"]}\n";
  }
};
using ProfileClock=std::chrono::steady_clock;
inline double profile_seconds(ProfileClock::time_point b){return std::chrono::duration<double>(ProfileClock::now()-b).count();}
struct LogProfile {double control_csv=0,contact_csv=0,event_csv=0,cycle_csv=0;double total()const{return control_csv+contact_csv+event_csv+cycle_csv;}};
LogProfile* log_profile=nullptr;
struct FrameTimes {double setup=0,scene=0,style=0,render=0,overlay=0,swap=0,poll=0;double total()const{return setup+scene+style+render+overlay+swap+poll;}};
struct Viewer {
  std::atomic<bool> async_mode{false},closed_flag{false},session_done{false};
  std::mutex display_mutex;
  std::unique_ptr<mjData,decltype(&mj_deleteData)> latest{nullptr,mj_deleteData},display{nullptr,mj_deleteData};
  const mjModel* display_model=nullptr;const Mapping* display_map=nullptr;
  std::thread::id owner=std::this_thread::get_id();
  fs::path profile_folder;unsigned epoch=0,seen_epoch=0;bool profile_written=false;
  ProfileClock::time_point display_start{};double latest_time=0,finish_wall=0,finish_pause=0,next_present=0;
  std::string display_experiment,display_phase,display_status;
  std::vector<FrameTimes> actual_frames;std::ofstream display_csv;
  double actual_poll_s=0;
  void begin_async_session(const fs::path& out){std::lock_guard<std::mutex> guard(display_mutex);profile_folder=out;++epoch;session_done=false;latest_time=0;display_start=ProfileClock::now();}
  void end_async_session(double sim,double elapsed,double pause){std::lock_guard<std::mutex> guard(display_mutex);(void)sim;finish_wall=elapsed;finish_pause=pause;session_done=true;}
  bool closed()const{return async_mode?closed_flag.load():bool(glfwWindowShouldClose(window));}
  void save_display_profile(){
    if(profile_written||!session_done)return;
    const double active=finish_wall-finish_pause;double sum=0;for(auto f:actual_frames)sum+=f.total();
    std::ofstream out(profile_folder/"renderer_timing.json");out<<std::setprecision(17)<<"{\"threading\":\"physics_worker_gui_main\",\"visual_effects\":\"shadow_reflection_fog_off_display_only\",\"draw_calls\":"<<actual_frames.size()<<",\"active_wall_s\":"<<active<<",\"actual_fps\":"<<actual_frames.size()/std::max(.001,active)<<",\"draw_s\":"<<sum<<",\"extra_poll_s\":"<<actual_poll_s<<",\"frame_parts\":{";
    const std::array<const char*,7> keys={"setup","scene_update","style","render","overlay","swap","poll"};
    for(int k=0;k<7;++k){std::vector<double> a;double total=0;for(auto f:actual_frames){std::array<double,7> v={f.setup,f.scene,f.style,f.render,f.overlay,f.swap,f.poll};a.push_back(v[k]);total+=v[k];}std::sort(a.begin(),a.end());if(k)out<<',';out<<quote(keys[k])<<":{\"total_s\":"<<total<<",\"mean_s\":"<<(a.empty()?0:total/a.size())<<",\"p50_s\":"<<(a.empty()?0:a[a.size()/2])<<",\"p95_s\":"<<(a.empty()?0:a[std::min(a.size()-1,std::size_t(a.size()*.95))])<<",\"max_s\":"<<(a.empty()?0:a.back())<<'}';}
    out<<"}}\n";display_csv.flush();profile_written=true;
  }
  void present_async(const mjModel* m,const Mapping& map,int fps){
    const auto poll_start=ProfileClock::now();glfwPollEvents();actual_poll_s+=profile_seconds(poll_start);closed_flag=bool(glfwWindowShouldClose(window));
    double now=0;
    std::string experiment,phase,status;double t=0;bool have=false,done=false;
    {
      std::lock_guard<std::mutex> guard(display_mutex);
      now=profile_seconds(display_start);
      if(seen_epoch!=epoch){seen_epoch=epoch;actual_frames.clear();actual_poll_s=0;next_present=0;profile_written=false;display_csv.close();display_csv.open(profile_folder/"renderer_frames.csv");display_csv<<std::setprecision(17)<<"sim_s,wall_s,setup_s,scene_update_s,style_s,render_s,overlay_s,swap_s,poll_s\n";}
      if(epoch&&latest&&now>=next_present){if(!display)display.reset(mj_makeData(m));mj_copyData(display.get(),m,latest.get());experiment=display_experiment;phase=display_phase;status=display_status;t=latest_time;have=true;}
      done=session_done;
    }
    if(have){
      if(!profile_written){std::ostringstream s;s<<status<<"\nMAIN GUI: "<<actual_frames.size()/std::max(.001,now)<<" FPS | LIMIT="<<fps;status=s.str();}
      const auto ft=draw(m,display.get(),map,experiment,phase,t,status);
      next_present=now+1./fps;
      if(!profile_written){actual_frames.push_back(ft);display_csv<<t<<','<<now<<','<<ft.setup<<','<<ft.scene<<','<<ft.style<<','<<ft.render<<','<<ft.overlay<<','<<ft.swap<<','<<ft.poll<<'\n';}
    }
    if(done){std::lock_guard<std::mutex> guard(display_mutex);save_display_profile();}
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  FastHud fast_hud;bool fast_text=true;
  GLFWwindow* window=nullptr; bool initialized=false;std::atomic<bool> paused{false},replay{false};
  mjvCamera camera{}; mjvOption option{}; mjvScene scene{}; mjrContext context{};
  double x=0,y=0;
  explicit Viewer(const mjModel* m,int vsync,bool fast=true):fast_text(fast) {
    mjv_defaultCamera(&camera); mjv_defaultOption(&option); mjv_defaultScene(&scene); mjr_defaultContext(&context);
    glfwSetErrorCallback([](int code,const char* message){std::cerr<<"GLFW "<<code<<": "<<message<<'\n';});
    try {
      ensure(glfwInit(),"GUI_GLFW_INIT_FAILED"); initialized=true;
      window=glfwCreateWindow(1280,800,"ClimbRobot R4_2 | Diagonal Pair | SIM_ONLY | Space: play/pause | R: replay",nullptr,nullptr);
      ensure(window,"GUI_WINDOW_CREATE_FAILED"); glfwMakeContextCurrent(window); glfwSwapInterval(vsync); glfwSetWindowUserPointer(window,this);
      glfwSetKeyCallback(window,[](GLFWwindow* w,int key,int,int action,int){if(action!=GLFW_PRESS)return;auto& v=*static_cast<Viewer*>(glfwGetWindowUserPointer(w));if(key==GLFW_KEY_ESCAPE){v.closed_flag=true;glfwSetWindowShouldClose(w,1);}if(key==GLFW_KEY_SPACE)v.paused=!v.paused;if(key==GLFW_KEY_R){v.replay=true;v.paused=false;}});
      glfwSetWindowCloseCallback(window,[](GLFWwindow* w){auto& v=*static_cast<Viewer*>(glfwGetWindowUserPointer(w));v.closed_flag=true;});
      glfwSetCursorPosCallback(window,[](GLFWwindow* w,double nx,double ny){auto& v=*static_cast<Viewer*>(glfwGetWindowUserPointer(w));if(glfwGetMouseButton(w,GLFW_MOUSE_BUTTON_LEFT)==GLFW_PRESS){v.camera.azimuth-=0.3*(nx-v.x);v.camera.elevation=std::clamp(v.camera.elevation-0.3*(ny-v.y),-85.0,-10.0);}v.x=nx;v.y=ny;});
      glfwSetScrollCallback(window,[](GLFWwindow* w,double,double dy){auto& v=*static_cast<Viewer*>(glfwGetWindowUserPointer(w));v.camera.distance=std::clamp(v.camera.distance*std::exp(-0.1*dy),0.8,3.0);});
      mjv_makeScene(m,&scene,3000); mjr_makeContext(m,&context,mjFONTSCALE_150);
      camera.azimuth=135; camera.elevation=-45; camera.distance=1.25;
    } catch(...) { cleanup(); throw; }
  }
  void cleanup(){mjr_freeContext(&context);mjv_freeScene(&scene);if(window)glfwDestroyWindow(window);window=nullptr;if(initialized)glfwTerminate();initialized=false;}
  ~Viewer(){cleanup();}
  FrameTimes draw(const mjModel* m,mjData* d,const Mapping& map,const std::string& experiment,const std::string& phase,double t,const std::string& status) {
    if(async_mode&&std::this_thread::get_id()!=owner){std::lock_guard<std::mutex> guard(display_mutex);if(!latest)latest.reset(mj_makeData(m));mj_copyData(latest.get(),m,d);display_experiment=experiment;display_phase=phase;display_status=status;latest_time=t;return {};}
    FrameTimes ft;auto tick=ProfileClock::now();
    std::copy_n(d->xpos+3*map.base,3,camera.lookat);
    mjrRect viewport{0,0,0,0};glfwGetFramebufferSize(window,&viewport.width,&viewport.height);
    ft.setup=profile_seconds(tick);tick=ProfileClock::now();
    mjv_updateScene(m,d,&option,nullptr,&camera,mjCAT_ALL,&scene);
    ft.scene=profile_seconds(tick);tick=ProfileClock::now();
    const int root_body=m->jnt_bodyid[map.joint[0]];
    for(int g=0;g<scene.ngeom;++g) if(scene.geoms[g].objtype==mjOBJ_GEOM && scene.geoms[g].objid>=0){
      int b=m->geom_bodyid[scene.geoms[g].objid];while(b>0 && b!=root_body)b=m->body_parentid[b];
      int rb=m->jnt_bodyid[map.joint[12]];int rbtest=m->geom_bodyid[scene.geoms[g].objid];while(rbtest>0 && rbtest!=rb)rbtest=m->body_parentid[rbtest]; if(b==root_body || rbtest==rb){scene.geoms[g].rgba[0]=1.0f;scene.geoms[g].rgba[1]=0.55f;scene.geoms[g].rgba[2]=0.12f;} else if(m->geom_bodyid[scene.geoms[g].objid]>map.base){scene.geoms[g].rgba[0]=0.2f;scene.geoms[g].rgba[1]=0.6f;scene.geoms[g].rgba[2]=1.0f;}
    }
    ft.style=profile_seconds(tick);tick=ProfileClock::now();
    if(async_mode){scene.flags[mjRND_SHADOW]=0;scene.flags[mjRND_REFLECTION]=0;scene.flags[mjRND_FOG]=0;}
    mjr_render(viewport,&scene,&context);
    ft.render=profile_seconds(tick);tick=ProfileClock::now();
    std::ostringstream label;label<<"Experiment "<<experiment<<" | "<<phase<<" | t="<<std::fixed<<std::setprecision(3)<<t<<" s\n16-axis joint PD; Kp=120 Kd=2.5\n"<<status<<"\nOrange: FL + RR; Blue: FR + RL | Space pause/resume | R replay | Esc close";
    if(fast_text)fast_hud.draw(viewport.width,viewport.height,label.str());
    else mjr_overlay(mjFONT_NORMAL,mjGRID_TOPLEFT,viewport,label.str().c_str(),nullptr,&context);
    
    ft.overlay=profile_seconds(tick);tick=ProfileClock::now();
    glfwSwapBuffers(window);ft.swap=profile_seconds(tick);tick=ProfileClock::now();
    glfwPollEvents();ft.poll=profile_seconds(tick);return ft;
  }
};
struct Stats {
  Joints max_error{}, sum_error2{}, settled_error2{}, max_speed{}, saturation_duration{}, max_saturation_duration{};
  std::array<unsigned long,axes> pd_updates{}, saturated_steps{};
  std::array<double,4> loss_duration{}, max_loss{}, slip_duration{}, max_slip{}, min_force{}, max_force{};
  std::array<std::array<double,3>,4> previous_foot{}, loaded_anchor{};
  std::array<bool,4> previous_loaded{}, slipping{}, have_anchor{};
  std::array<unsigned long,4> settled_loaded{};
  unsigned long samples=0,settled_samples=0; double min_height=1e9,max_drop=0,max_roll=0,max_pitch=0,max_yaw=0,max_torque=0,min_contact_distance=1e9,max_settled_speed=0;
  int collision_events=0,slip_events=0,contact_loss_events=0;bool have_previous=false;
  std::set<std::pair<int,int>> previous_collisions;
  Stats(){min_force.fill(1e9);}
};
struct Observation {
  Joints q{},dq{},ddq{};std::array<double,3> base{},rpy{};
  std::array<std::array<double,3>,4> feet{};std::array<double,4> force{},speed{},bottom{};
  int unexpected=0;double min_distance=1e9;std::string stop_reason;
};
void event(std::ofstream& out,double t,const std::string& kind,const std::string& object,double value){auto tick=ProfileClock::now();out<<t<<','<<kind<<','<<object<<','<<value<<'\n';if(log_profile)log_profile->event_csv+=profile_seconds(tick);}
Observation observe(const mjModel* m,mjData* d,const Mapping& map,Stats& stats,std::ofstream& events,
                    std::ofstream& contacts,double t,double dt,double initial_height,double total) {
  Observation o;o.q=map.positions(d);o.dq=map.velocities(d);for(int k=0;k<16;++k)o.ddq[k]=d->qacc[map.dof[k]];
  for(int i=0;i<m->nq;++i)ensure(std::isfinite(d->qpos[i]),"NONFINITE_QPOS");
  for(int i=0;i<m->nv;++i)ensure(std::isfinite(d->qvel[i])&&std::isfinite(d->qacc[i]),"NONFINITE_VELOCITY_OR_ACCELERATION");
  for(int i=0;i<m->nu;++i)ensure(std::isfinite(d->ctrl[i]),"NONFINITE_CTRL");
  for(int w=0;w<mjNWARNING;++w)ensure(d->warning[w].number==0,"MUJOCO_WARNING_"+std::to_string(w));
  std::copy_n(d->xpos+3*map.base,3,o.base.begin());const auto* r=d->xmat+9*map.base;
  o.rpy={std::atan2(r[7],r[8]),std::asin(std::clamp(-r[6],-1.0,1.0)),std::atan2(r[3],r[0])};
  std::set<std::pair<int,int>> collisions;
  for(int c=0;c<d->ncon;++c){const auto& contact=d->contact[c];mjtNum wrench[6]{};mj_contactForce(m,d,c,wrench);
    const double normal=std::max(0.0,static_cast<double>(wrench[0]));int foot=-1;
    for(int s=0;s<4;++s)if((contact.geom1==map.floor&&contact.geom2==map.sole[s])||(contact.geom2==map.floor&&contact.geom1==map.sole[s])){o.force[s]+=normal;foot=s;}
    o.min_distance=std::min(o.min_distance,static_cast<double>(contact.dist));
    auto contact_log_begin=ProfileClock::now();contacts<<t<<','<<mj_id2name(m,mjOBJ_GEOM,contact.geom1)<<','<<mj_id2name(m,mjOBJ_GEOM,contact.geom2)<<','<<contact.dist<<','<<normal<<','<<foot<<','<<contact.pos[0]<<','<<contact.pos[1]<<','<<contact.pos[2]<<'\n';if(log_profile)log_profile->contact_csv+=profile_seconds(contact_log_begin);
    if(foot<0&&contact.dist<0&&normal>cfg::unexpected_contact_force){++o.unexpected;auto pair=std::minmax(contact.geom1,contact.geom2);collisions.emplace(pair.first,pair.second);
      if(!stats.previous_collisions.count({pair.first,pair.second})){++stats.collision_events;event(events,t,"unexpected_collision",std::to_string(pair.first)+"_"+std::to_string(pair.second),normal);}}
  }
  stats.previous_collisions=collisions;stats.min_contact_distance=std::min(stats.min_contact_distance,o.min_distance);
  for(int s=0;s<4;++s){std::copy_n(d->site_xpos+3*map.site[s],3,o.feet[s].begin());const int g=map.sole[s];const auto* rot=d->geom_xmat+9*g;
    o.bottom[s]=d->geom_xpos[3*g+2];for(int a=0;a<3;++a)o.bottom[s]-=std::abs(rot[6+a])*m->geom_size[3*g+a];
    if(stats.have_previous&&dt>0)o.speed[s]=std::hypot(o.feet[s][0]-stats.previous_foot[s][0],o.feet[s][1]-stats.previous_foot[s][1])/dt;
    const bool loaded=o.force[s]>=cfg::support_force;
    if(!loaded){stats.loss_duration[s]+=dt;if(stats.previous_loaded[s]||!stats.have_previous){++stats.contact_loss_events;event(events,t,"contact_unloaded_begin",cfg::legs[s],o.force[s]);}}
    else {if(!stats.previous_loaded[s])event(events,t,"contact_loaded",cfg::legs[s],o.force[s]);stats.loss_duration[s]=0;}
    stats.max_loss[s]=std::max(stats.max_loss[s],stats.loss_duration[s]);stats.previous_loaded[s]=loaded;
    if(o.force[s]>=cfg::slip_load){if(!stats.have_anchor[s]){stats.loaded_anchor[s]=o.feet[s];stats.have_anchor[s]=true;}
      stats.max_slip[s]=std::max(stats.max_slip[s],std::hypot(o.feet[s][0]-stats.loaded_anchor[s][0],o.feet[s][1]-stats.loaded_anchor[s][1]));
    }else stats.have_anchor[s]=false;
    if(o.force[s]>=cfg::slip_load&&o.speed[s]>cfg::slip_speed){stats.slip_duration[s]+=dt;if(stats.slip_duration[s]>=cfg::slip_confirm&&!stats.slipping[s]){stats.slipping[s]=true;++stats.slip_events;event(events,t,"loaded_slip_confirmed",cfg::legs[s],o.speed[s]);}}
    else {if(stats.slipping[s])event(events,t,"loaded_slip_end",cfg::legs[s],o.speed[s]);stats.slipping[s]=false;stats.slip_duration[s]=0;}
    stats.min_force[s]=std::min(stats.min_force[s],o.force[s]);stats.max_force[s]=std::max(stats.max_force[s],o.force[s]);stats.previous_foot[s]=o.feet[s];
    if(t>=total-cfg::settled_window-1e-10&&loaded)++stats.settled_loaded[s];
    if(o.bottom[s]<-cfg::max_penetration)o.stop_reason="SEVERE_SOLE_PENETRATION_"+std::string(cfg::legs[s]);
    if(d->eq_active[map.weld[s]])o.stop_reason="UNEXPECTED_ACTIVE_SUCTION";
  }
  stats.have_previous=true;stats.min_height=std::min(stats.min_height,o.base[2]);stats.max_drop=std::max(stats.max_drop,initial_height-o.base[2]);
  stats.max_roll=std::max(stats.max_roll,std::abs(o.rpy[0]));stats.max_pitch=std::max(stats.max_pitch,std::abs(o.rpy[1]));stats.max_yaw=std::max(stats.max_yaw,std::abs(o.rpy[2]));
  if(o.base[2]<cfg::severe_base_height)o.stop_reason="SEVERE_BASE_HEIGHT";
  if(std::abs(o.rpy[0])>cfg::severe_tilt||std::abs(o.rpy[1])>cfg::severe_tilt)o.stop_reason="SEVERE_BASE_TILT";
  if(o.min_distance<-cfg::max_penetration)o.stop_reason="SEVERE_CONTACT_PENETRATION";
  if(o.unexpected)o.stop_reason="UNEXPECTED_COLLISION";
  return o;
}
void header(std::ostream& out,const Mapping& map){out<<"time_s,model_time_s,phase,cycle,cycle_kind,active_group";for(std::size_t k=0;k<axes;++k)for(const char* field:{"q_ref_rad","q_measured_rad","dq_ref_rad_s","ddq_ref_rad_s2","dq_measured_rad_s","ddq_measured_rad_s2","pd_raw_nm","torque_applied_nm","error_rad","saturated"})out<<','<<map.name[k]<<'_'<<field;
  out<<",base_x_m,base_y_m,base_z_m,roll_rad,pitch_rad,yaw_rad";for(const auto* leg:cfg::legs)for(const char* field:{"x_m","y_m","z_m","fz_N","xy_speed_m_s","bottom_z_m"})out<<','<<leg<<'_'<<field;
  out<<",contact_count,minimum_contact_distance_m,unexpected_contact_count\n";
}
void row(std::ostream& out,double t,double model_time,const std::string& phase,const Reference& ref,const Observation& o,const Joints& raw,const Joints& torque,const std::array<int,axes>& saturated,const mjData* d,int cycle,const std::string& kind,const std::string& active){out<<t<<','<<model_time<<','<<phase<<','<<cycle<<','<<kind<<','<<active;for(std::size_t k=0;k<axes;++k)out<<','<<ref.q[k]<<','<<o.q[k]<<','<<ref.dq[k]<<','<<ref.ddq[k]<<','<<o.dq[k]<<','<<o.ddq[k]<<','<<raw[k]<<','<<torque[k]<<','<<ref.q[k]-o.q[k]<<','<<saturated[k];for(double v:o.base)out<<','<<v;for(double v:o.rpy)out<<','<<v;for(int s=0;s<4;++s)out<<','<<o.feet[s][0]<<','<<o.feet[s][1]<<','<<o.feet[s][2]<<','<<o.force[s]<<','<<o.speed[s]<<','<<o.bottom[s];out<<','<<d->ncon<<','<<(o.min_distance==1e9?0:o.min_distance)<<','<<o.unexpected<<'\n';}


} // namespace
