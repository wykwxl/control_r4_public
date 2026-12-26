// 功能与用途：将原转向规划绑定共享模型并导出有限R4_2转向参考，不导入仿真航向反馈。
// Bind v1-1's original TeleopPlanner to the shared, finite R4_2 CSV contract.
// No simulator yaw, package Mock backend, calibration or motor access is used.
#include "common.hpp"
#include "r4_position/teleop.hpp"
#include <cctype>

int main(int argc,char** argv) {
  try {
    fs::path output;int cycles=1;bool modelOnly=false;std::string direction;
    for(int i=1;i<argc;++i) {
      const std::string option=argv[i];
      if(option=="--check-model"){modelOnly=true;continue;}
      if(option=="--check-gait")continue;
      ensure(i+1<argc,"Missing value for "+option);const std::string value=argv[++i];
      if(option=="--hardware-trajectory")output=value;
      else if(option=="--direction")direction=value;
      else if(option=="--cycles") {
        ensure(value=="1"||value=="2"||value=="4"||value=="8","Turn supports 1/2/4/8 full 7s cycles");
        cycles=std::stoi(value);
      } else throw std::runtime_error("Unknown turn export option "+option);
    }
    ensure(modelOnly||direction=="left"||direction=="right","Select --direction left or right; turn angle is not measured");
    auto modelHash=file_sha256(ANGLE_DEFAULT_MODEL);
    std::transform(modelHash.begin(),modelHash.end(),modelHash.begin(),[](unsigned char c){return static_cast<char>(std::tolower(c));});
    ensure(modelHash==R4_MODEL_SHA,"Shared R4 model changed; rebuild before exporting");
    char error[2048]{};
    std::unique_ptr<mjModel,decltype(&mj_deleteModel)> model(mj_loadXML(ANGLE_DEFAULT_MODEL,nullptr,error,sizeof(error)),mj_deleteModel);
    ensure(bool(model),error);Mapping mapping(model.get());
    const auto& joints=r4_mvp::logical_joints();
    for(int j=0;j<16;++j)ensure(mapping.name[j]==joints[j].name,"Action axis order differs from shared XML");
    if(modelOnly){std::cout<<"R4_2 v1-1 action profile; shared XML="<<ANGLE_DEFAULT_MODEL<<"; no motor access\n";return 0;}
    const auto mode=direction=="left"?r4_mvp::MotionMode::TurnLeft:r4_mvp::MotionMode::TurnRight;
    r4_mvp::TeleopPlanner planner;
    ensure(planner.command_interval_s()==.01&&planner.half_period_s()==3.5,"Unexpected action timing");
    const int ticks=300+700*cycles;
    const auto temporary=fs::path(output.string()+".partial");std::ofstream csv;
    if(!output.empty()) {
      ensure(!fs::exists(output)&&!fs::exists(temporary),"Export requires a new file; existing trajectory is preserved");
      if(!output.parent_path().empty())fs::create_directories(output.parent_path());
      csv.open(temporary);ensure(bool(csv),"Cannot create turn trajectory");
      csv<<std::setprecision(17)<<"# im6014_r4_trajectory version=R4_2 schema=1 rate_hz=100 model_sha256=" R4_MODEL_SHA "\n"
         <<"t_s,phase,swing_leg";
      for(const char* field:{"_q_cmd_rad","_dq_cmd_rad_s","_tau_ff_nm"})for(const auto& name:mapping.name)csv<<','<<name<<field;
      for(const auto* leg:cfg::legs)csv<<','<<leg<<"_support";
      csv<<'\n';
    }
    try {
      for(int tick=0;tick<=ticks;++tick) {
        const double t=tick*.01;r4_mvp::ReferenceSample ref;
        if(tick<300){ref.phase="HOME_REFERENCE";ref.scheduled_group="NONE";}
        else if(tick==ticks) {
          ref=planner.sample(static_cast<std::uint64_t>(2*cycles-1),3.5,t,mode).reference;
          ref.phase="COMPLETE_HOLD";ref.scheduled_group="NONE";
        } else {
          const int moving=tick-300;
          ref=planner.sample(static_cast<std::uint64_t>(moving/350),(moving%350)*.01,t,mode).reference;
        }
        std::array<double,4> load{{1,1,1,1}};
        if(ref.phase.find("LIFT")!=std::string::npos||ref.phase.find("ADVANCE")!=std::string::npos||ref.phase.find("LOWER")!=std::string::npos) {
          ensure(ref.scheduled_group=="A_FL_RR"||ref.scheduled_group=="B_FR_RL","Unknown planned turn support group");
          load=ref.scheduled_group=="A_FL_RR"?std::array<double,4>{{0,1,1,0}}:std::array<double,4>{{1,0,0,1}};
        }
        for(int j=0;j<16;++j) {
          ensure(std::isfinite(ref.q_ref[j])&&ref.q_ref[j]>=mapping.limits.minimum[j]&&ref.q_ref[j]<=mapping.limits.maximum[j],"Turn reference outside shared XML range");
          ensure(std::isfinite(ref.dq_ref[j]),"Nonfinite turn velocity");
          if(j%4==3)ensure(ref.q_ref[j]==0&&ref.dq_ref[j]==0,"J4 HOME hold changed");
          if(j%4==2)ensure(std::abs(ref.q_ref[j]+.9*ref.q_ref[j-2])<1e-10,"J1/J3 turn coupling changed");
        }
        if(csv.is_open()) {
          csv<<t<<','<<ref.phase<<",-1";
          for(double q:ref.q_ref)csv<<','<<q;
          for(double dq:ref.dq_ref)csv<<','<<dq;
          for(int j=0;j<16;++j)csv<<",0";
          for(double value:load)csv<<','<<value;
          csv<<'\n';
        }
      }
      if(csv.is_open()) {
        csv.close();ensure(bool(csv),"Turn export write failed");fs::rename(temporary,output);
        std::ofstream meta(output.string()+".manifest.json");
        meta<<"{\"version\":\"R4_2\",\"profile\":\"V1_1_WSAD_J140_A090_J4_HOME_HOLD\",\"direction\":"<<quote(direction)
            <<",\"rate_hz\":100,\"rows\":"<<ticks+1<<",\"cycles\":"<<cycles<<",\"duration_s\":"<<ticks*.01
            <<",\"warmup_s\":3,\"period_s\":7,\"endpoint_included\":true,\"yaw_feedback\":false,\"target_yaw_degrees\":null,"
              "\"hardware_approved\":false,\"contact_source\":\"planned_phase_not_measured\",\"tau_feedforward\":\"zero\","
              "\"source\":\"Original v1-1 TeleopPlanner, finite same-mode half-cycles; simulator yaw stop is not used\","
              "\"source_profile_sha256\":\"" R4_ACTION_SOURCE_SHA "\",\"source_model_sha256\":\""<<r4_mvp::admitted_model_sha256()
            <<"\",\"model_sha256\":\"" R4_MODEL_SHA "\",\"csv_sha256\":"<<quote(file_sha256(output.string()))<<"}\n";
        ensure(bool(meta),"Cannot write turn manifest");
      }
      std::cout<<"R4_2 "<<direction<<" reference prepared: cycles="<<cycles<<" samples="<<ticks+1
               <<"; no yaw feedback or fixed-angle guarantee; no serial opened\n";return 0;
    } catch(...) {csv.close();if(!output.empty()){std::error_code ignored;fs::remove(temporary,ignored);}throw;}
  } catch(const std::exception& error){std::cerr<<"R4_2 turn export: "<<error.what()<<'\n';return 1;}
}
