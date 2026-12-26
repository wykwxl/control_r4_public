// 功能与用途：从原WSAD规划器导出有限100Hz硬件参考，不导入仿真力矩或机身反馈控制。
// Finite 100Hz hardware references from the unmodified R5 WSAD planner.
// Simulator yaw/PD/torque and synthetic feedback are never motor commands.
#include "r4_position/teleop.hpp"
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace fs=std::filesystem;
void require(bool yes,const char* why){if(!yes)throw std::runtime_error(why);}
int main(int argc,char** argv) {
  fs::path output,partial;
  try {
    std::string direction="forward";int cycles=2;
    for(int i=1;i<argc;++i) {
      const std::string key=argv[i];require(++i<argc,"option needs a value");const std::string value=argv[i];
      if(key=="--direction")direction=value;
      else if(key=="--cycles") {
        require(value=="1"||value=="2"||value=="4"||value=="8","cycles must be 1/2/4/8");cycles=std::stoi(value);
      } else if(key=="--output")output=value;
      else throw std::runtime_error("unknown exporter option");
    }
    using r4_mvp::MotionMode;
    require(direction=="forward"||direction=="backward"||direction=="left"||direction=="right","unknown action");
    require(!output.empty(),"--output required");
    require(std::string(r4_mvp::admitted_model_sha256())==R5_MODEL_SHA,"planner and R5 XML identities differ");
    const auto mode=direction=="forward"?MotionMode::Forward:direction=="backward"?MotionMode::Backward:
                    direction=="left"?MotionMode::TurnLeft:MotionMode::TurnRight;
    r4_mvp::TeleopPlanner planner;
    require(planner.command_interval_s()==.01&&planner.half_period_s()==3.5,"unexpected timing");
    const int ticks=300+700*cycles;partial=output.string()+".partial";
    require(!fs::exists(output)&&!fs::exists(partial),"export requires a new output path");
    if(!output.parent_path().empty())fs::create_directories(output.parent_path());
    std::ofstream out(partial);require(bool(out),"cannot open output");out<<std::setprecision(17);
    out<<"# im6014_r4_trajectory version=R5_2-1 schema=1 rate_hz=100 model_sha256=" R5_MODEL_SHA "\n";
    out<<"t_s,phase,swing_leg";
    const auto& joints=r4_mvp::logical_joints();
    for(const char* suffix:{"_q_cmd_rad","_dq_cmd_rad_s","_tau_ff_nm"})for(const auto& j:joints)out<<','<<j.name<<suffix;
    for(const char* leg:{"front_left","front_right","rear_left","rear_right"})out<<','<<leg<<"_support";
    out<<'\n';
    auto boundary=planner.boundary(0,mode);r4_mvp::Axes nextBoundary{};
    for(double value:boundary)require(std::abs(value)<1e-10,"initial reference must match HOME");
    r4_mvp::ReferenceSample ref;
    for(int tick=0;tick<=ticks;++tick) {
      const double t=tick*.01;std::array<double,4> load{{1,1,1,1}};
      if(tick<300) {ref={};ref.phase="HOME_REFERENCE";}
      else if(tick==ticks) {
        ref=planner.transition_sample(boundary,2*cycles-1,3.5,t,mode).reference;
        ref.phase="COMPLETE_HOLD";ref.dq_ref={};
      } else {
        const int moving=tick-300,half=moving/350,local=moving%350;
        if(local==0&&half>0)boundary=nextBoundary;
        ref=planner.transition_sample(boundary,half,local*.01,t,mode).reference;
        if(local==0)nextBoundary=planner.transition_sample(boundary,half,3.5,t+3.5,mode).reference.q_ref;
        if(ref.phase.find("LIFT")!=std::string::npos||ref.phase.find("ADVANCE")!=std::string::npos||ref.phase.find("LOWER")!=std::string::npos) {
          require(ref.scheduled_group=="A_FL_RR"||ref.scheduled_group=="B_FR_RL","unknown diagonal group");
          load=ref.scheduled_group=="A_FL_RR"?std::array<double,4>{{0,1,1,0}}:std::array<double,4>{{1,0,0,1}};
        }
      }
      for(int j=0;j<16;++j) {
        require(std::isfinite(ref.q_ref[j])&&std::isfinite(ref.dq_ref[j]),"nonfinite reference");
        require(ref.q_ref[j]>=joints[j].minimum_rad&&ref.q_ref[j]<=joints[j].maximum_rad,"reference outside XML range");
        if(j%4==3)require(std::abs(ref.q_ref[j])<1e-12&&std::abs(ref.dq_ref[j])<1e-12,"J4 HOME hold changed");
        if(j%4==2)require(std::abs(ref.q_ref[j]+.9*ref.q_ref[j-2])<1e-10,"J1/J3 coupling changed");
      }
      out<<t<<','<<ref.phase<<",-1";
      for(double v:ref.q_ref)out<<','<<v;
      for(double v:ref.dq_ref)out<<','<<v;
      for(int j=0;j<16;++j)out<<",0";
      for(double v:load)out<<','<<v;
      out<<'\n';
    }
    out.close();require(bool(out),"trajectory write failed");fs::rename(partial,output);
    std::ofstream meta(output.string()+".source.json");
    meta<<"{\"version\":\"R5_2-1\",\"direction\":\""<<direction<<"\",\"cycles\":"<<cycles
        <<",\"model_sha256\":\"" R5_MODEL_SHA "\",\"source_sha256\":\"" R5_SOURCE_SHA "\",\"yaw_feedback\":false}\n";
    require(bool(meta),"source manifest write failed");
    std::cout<<"R5_2-1 "<<direction<<" "<<cycles<<" finite 7s cycles; no motor access\n";
    return 0;
  } catch(const std::exception& e){std::cerr<<"R5 export: "<<e.what()<<'\n';return 1;}
}
