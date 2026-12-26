// 功能与用途：将独立后退规划适配为有限R4_2硬件参考，保持与前进导出入口分离。
// Adapt the uploaded Backward V1 planner to the existing R4_2 55-column contract.
// This executable links only backward_position_profile; forward export is separate.
// Calibration, gains, HOME and motor communication remain in r4ctl.
#include "common.hpp"
#include "r4_position/trajectory.hpp"
#include <cctype>

int main(int argc,char** argv) {
  try {
    fs::path output;int cycles=8;bool modelOnly=false;
    for(int i=1;i<argc;++i) {
      const std::string option=argv[i];
      if(option=="--check-model"){modelOnly=true;continue;}
      if(option=="--check-gait")continue;
      ensure(i+1<argc,"Missing value for "+option);const std::string value=argv[++i];
      if(option=="--hardware-trajectory")output=value;
      else if(option=="--cycles") {
        ensure(value=="2"||value=="4"||value=="8","Uploaded frozen profile supports 2/4/8 full 7s cycles");
        cycles=std::stoi(value);
      } else throw std::runtime_error("Unknown export option "+option);
    }
    auto modelHash=file_sha256(ANGLE_DEFAULT_MODEL);
    std::transform(modelHash.begin(),modelHash.end(),modelHash.begin(),[](unsigned char c){return static_cast<char>(std::tolower(c));});
    ensure(modelHash==R4_MODEL_SHA,"Shared R4 model changed; rebuild before exporting");
    char error[2048]{};
    std::unique_ptr<mjModel,decltype(&mj_deleteModel)> model(mj_loadXML(ANGLE_DEFAULT_MODEL,nullptr,error,sizeof(error)),mj_deleteModel);
    ensure(bool(model),error);Mapping mapping(model.get());
    const auto& joints=r4_mvp::logical_joints();
    for(int j=0;j<16;++j)ensure(mapping.name[j]==joints[j].name,"Uploaded logical axis order differs from shared XML");
    if(modelOnly) {
      double mass=0;for(int b=1;b<model->nbody;++b)mass+=model->body_mass[b];
      std::cout<<"R4_2 BACKWARD_V1_J140_A090_J4_HOME_HOLD; shared XML="<<ANGLE_DEFAULT_MODEL
               <<" nq="<<model->nq<<" nv="<<model->nv<<" nu="<<model->nu<<" mass_kg="<<mass<<'\n';return 0;
    }
    r4_mvp::FrozenConfig config;config.cycles=cycles;r4_mvp::Planner plan(config);
    for(const auto& b:plan.boundaries())ensure(b.max_q_jump_rad==0&&b.max_dq_jump_rad_s==0&&b.max_ddq_jump_rad_s2==0,"Frozen planner C2 boundary changed");
    const auto temporary=fs::path(output.string()+".partial");std::ofstream csv;
    if(!output.empty()) {
      ensure(!fs::exists(output)&&!fs::exists(temporary),"Export requires a new output file; existing trajectory is preserved");
      if(!output.parent_path().empty())fs::create_directories(output.parent_path());
      csv.open(temporary);ensure(bool(csv),"Cannot create trajectory export");
      csv<<std::setprecision(17)<<"# im6014_r4_trajectory version=R4_2 schema=1 rate_hz=100 model_sha256=" R4_MODEL_SHA "\n"
         <<"t_s,phase,swing_leg";
      for(const char* field:{"_q_cmd_rad","_dq_cmd_rad_s","_tau_ff_nm"})for(const auto& name:mapping.name)csv<<','<<name<<field;
      for(const auto* leg:cfg::legs)csv<<','<<leg<<"_support";
      csv<<'\n';
    }
    try {
      const int ticks=std::lround(plan.total_s()*100);
      for(int tick=0;tick<=ticks;++tick) {
        const double t=tick*.01;const auto ref=plan.sample(t);
        std::array<double,4> load{{1,1,1,1}};
        if(ref.phase.find("LIFT")!=std::string::npos||ref.phase.find("ADVANCE")!=std::string::npos||ref.phase.find("LOWER")!=std::string::npos)
          load=ref.scheduled_group=="A_FL_RR"?std::array<double,4>{{0,1,1,0}}:std::array<double,4>{{1,0,0,1}};
        for(int j=0;j<16;++j) {
          ensure(std::isfinite(ref.q_ref[j])&&ref.q_ref[j]>=mapping.limits.minimum[j]&&ref.q_ref[j]<=mapping.limits.maximum[j],"Reference outside shared XML joint range");
          ensure(std::isfinite(ref.dq_ref[j]),"Nonfinite analytic derivative");
          if(j%4==3)ensure(ref.q_ref[j]==0&&ref.dq_ref[j]==0,"Uploaded J4 HOME hold changed");
        }
        if(csv.is_open()) {
          csv<<t<<','<<ref.phase<<",-1";
          for(double q:ref.q_ref)csv<<','<<q;
          for(double dq:ref.dq_ref)csv<<','<<dq;
          for(int j=0;j<16;++j)csv<<",0";
          for(double w:load)csv<<','<<w;
          csv<<'\n';
        }
      }
      if(csv.is_open()) {
        csv.close();ensure(bool(csv),"Trajectory export write failed");fs::rename(temporary,output);
        std::ofstream meta(output.string()+".manifest.json");
        meta<<"{\"version\":\"R4_2\",\"profile\":\"BACKWARD_V1_J140_A090_J4_HOME_HOLD\",\"direction\":\"backward\",\"rate_hz\":100,\"rows\":"<<ticks+1
            <<",\"duration_s\":"<<plan.total_s()<<",\"cycles\":"<<cycles<<",\"period_s\":7,\"warmup_s\":3,\"endpoint_included\":true,"
              "\"source_reference_rows\":5900,\"source\":\"Uploaded Backward V1 C++ planner; unchanged q and analytic dq; terminal hold endpoint included\","
              "\"hardware_approved\":false,\"contact_source\":\"planned_phase_not_measured\",\"tau_feedforward\":\"zero\","
              "\"source_model_sha256\":\""<<r4_mvp::admitted_model_sha256()<<"\",\"model_sha256\":\"" R4_MODEL_SHA "\",\"csv_sha256\":"
            <<quote(file_sha256(output.string()))<<"}\n";ensure(bool(meta),"Cannot write export manifest");
      }
      std::cout<<"R4_2 backward position reference PASS: cycles="<<cycles<<" samples="<<ticks+1<<" duration="<<plan.total_s()
               <<"s; period=7s, J1 swing=40->-3deg/support=-3->40deg, J3=-0.90*J1, J2=35deg, J4=HOME(0); no serial access\n";
      return 0;
    } catch(...) {csv.close();if(!output.empty()){std::error_code ignored;fs::remove(temporary,ignored);}throw;}
  } catch(const std::exception& e){std::cerr<<"R4_2 backward export: "<<e.what()<<'\n';return 1;}
}
