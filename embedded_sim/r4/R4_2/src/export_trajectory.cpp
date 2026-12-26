#include "common.hpp"
#include "study_plan.hpp"
// Offline reference generation only: named XML mapping; no Viewer, mj_step, or devices.
int main(int argc,char** argv){try{
 ensure(argc==2,"Usage: r4_export_trajectory NEW_OUTPUT_DIR");
 const fs::path out=argv[1];ensure(inside_project(out)&&!fs::exists(out),"New export directory inside package required");
 ensure(file_sha256(ANGLE_DEFAULT_MODEL)==cfg::formal_model_sha,"Formal XML changed");
 char error[2048]{};
 std::unique_ptr<mjModel,decltype(&mj_deleteModel)> m(mj_loadXML(ANGLE_DEFAULT_MODEL,nullptr,error,sizeof(error)),mj_deleteModel);
 ensure(bool(m),error);Mapping map(m.get());
 const auto a=fs::path(ANGLE_PROJECT_ROOT)/"tables/S3/startup_cycle.csv",b=a.parent_path()/"steady_cycle.csv";
 const StudyPlan plan(angle_v18::read_table(a),angle_v18::read_table(b),8,map.limits,angle_v18::candidate("V23_80"),false,.85,1);
 ensure(plan.total()==67,"Total duration changed");fs::create_directories(out);map.write(out/"model_joint_mapping.json",m.get());
 std::ofstream csv(out/"trajectory_v01_r4_1khz.csv");csv<<std::setprecision(17)<<"time_s";
 for(const char* suffix:{"_q_ref_rad","_dq_ref_rad_s","_ddq_ref_rad_s2"})for(const auto& name:map.name)csv<<','<<name<<suffix;
 csv<<'\n';Joints vmax{},amax{},jmax{};
 for(const auto& ch:plan.channels){auto e=ch.curve.extrema();double delta=std::abs(ch.goal-ch.start);int k=ch.axis;
  vmax[k]=std::max(vmax[k],delta*e.pv.magnitude/ch.duration);amax[k]=std::max(amax[k],delta*e.pa.magnitude/ch.duration/ch.duration);jmax[k]=std::max(jmax[k],delta*e.pj.magnitude/ch.duration/ch.duration/ch.duration);
  auto l=plan.sample_side(ch.begin,true),r=plan.sample_side(ch.begin,false);ensure(l.q==r.q&&l.dq==r.dq&&l.ddq==r.ddq,"C2 mismatch");
 }
 for(int tick=0;tick<67000;++tick){double t=tick*.001;auto r=plan.sample(t);csv<<t;
  for(const auto& values:{r.q,r.dq,r.ddq})for(double v:values){ensure(std::isfinite(v),"Nonfinite export");csv<<','<<v;}csv<<'\n';
 }
 csv.close();ensure(bool(csv),"Export write failed");auto terminal=plan.sample(67);
 std::ofstream f(out/"trajectory_manifest.json");f<<std::setprecision(17)<<"{\"version\":\"V0-1_R4\",\"source\":\"R4 V2.3 FastCycle (8s) frozen StudyPlan\",\"purpose\":\"SIMULATION_REFERENCE_NOT_HARDWARE_COMMANDS\",\"hardware_approved\":false,\"rows\":67000,\"interval_s\":0.001,\"planned_start_s\":0,\"planned_end_exclusive_s\":67,\"last_sample_s\":66.999,\"sampling\":\"Reference at left boundary t=n*0.001 of interval [t,t+0.001); t=67 only below, not an extra control tick\",\"joint_order\":[";
 for(int k=0;k<16;++k){if(k)f<<',';f<<quote(map.name[k]);}
 f<<"],\"units\":{\"q\":\"rad\",\"dq\":\"rad/s\",\"ddq\":\"rad/s^2\",\"time\":\"s\"},\"model_sha256\":"<<quote(cfg::formal_model_sha)<<",\"csv_sha256\":"<<quote(file_sha256((out/"trajectory_v01_r4_1khz.csv").string()))<<",\"startup_table_sha256\":"<<quote(file_sha256(a.string()))<<",\"steady_table_sha256\":"<<quote(file_sha256(b.string()))<<",\"exporter_sha256\":"<<quote(file_sha256("/proc/self/exe"))<<",\"terminal_q_ref_rad\":";array_json(f,terminal.q);
 f<<",\"terminal_dq_ref_rad_s\":";array_json(f,terminal.dq);f<<",\"terminal_ddq_ref_rad_s2\":";array_json(f,terminal.ddq);
 f<<",\"analytic_velocity_peak_rad_s\":";array_json(f,vmax);f<<",\"analytic_acceleration_peak_rad_s2\":";array_json(f,amax);f<<",\"analytic_jerk_peak_rad_s3\":";array_json(f,jmax);
 f<<",\"historical_30_50_rejection_gates_enabled\":false,\"hardware_send_rate_hz\":null,\"communication_backend\":\"NONE\"}\n";
 std::cout<<"Exported 67000 SIM_ONLY reference samples [0,67); no hardware backend\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}

