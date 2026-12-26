// 功能与用途：复用冻结规划器和曲线，导出双足分段参考及零力矩前馈。
#include "r4_position/trajectory.hpp"
#include "coordinated_curve.hpp"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <vector>

namespace fs=std::filesystem;
namespace {
constexpr double speedLimitRadS=100*3.14159265358979323846/180.;
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
void identity(std::ostream& out,std::optional<int> lift={},std::optional<int> swing={}) {
    out<<"{\"version\":\"R5_2-1\",\"profile\":\"R5_BIPED_FORWARD\",\"stage_revision\":1,\"sample_hz\":100,"
       <<"\"model_sha256\":\"" R5_MODEL_SHA "\",\"source_sha256\":\"" R5_BIPED_SOURCE_SHA "\"";
    if(lift)out<<",\"j2_lift_deg\":"<<*lift;
    if(swing)out<<",\"j1_swing_deg\":"<<*swing;
    out<<'}';
}

// Rebuild J1/J3 with the original polynomial and carry each half-cycle's endpoint forward.
std::vector<angle_v18::CoordinatedCurve> horizontalCurves(const r4_mvp::Planner& planner,int swing) {
    const auto& config=planner.config();
    const auto& joints=r4_mvp::logical_joints();
    angle_v1::Limits limits;
    limits.velocity.fill(speedLimitRadS);
    limits.acceleration.fill(angle_v1::rad(50)); // Original advisory metadata.
    for(std::size_t axis=0;axis<joints.size();++axis) {
        limits.minimum[axis]=joints[axis].minimum_rad;
        limits.maximum[axis]=joints[axis].maximum_rad;
    }
    std::vector<angle_v18::CoordinatedCurve> curves;
    curves.reserve(2*config.cycles);
    r4_mvp::Axes start{};
    for(unsigned half=0;half<2*config.cycles;++half) {
        const double halfEnd=config.home_reference_s+(half+1)*v2_design::half_period;
        const auto original=planner.sample(halfEnd).q_ref;
        r4_mvp::Axes goal{};
        for(std::size_t j1=0;j1<joints.size();j1+=4) {
            const double q=original[j1];
            const bool swingEndpoint=std::abs(q)==angle_v1::rad(config.j1_swing_deg);
            require(swingEndpoint||std::abs(q)==angle_v1::rad(config.j1_support_deg),
                    "unexpected frozen J1 endpoint");
            goal[j1]=swingEndpoint ? std::copysign(angle_v1::rad(swing),q) : q;
            goal[j1+2]=-config.alpha3*goal[j1];
        }
        const auto& curve=curves.emplace_back(start,goal,limits,v2_design::travel,true);
        for(double speed:curve.peak_velocity())
            require(speed<=speedLimitRadS+1e-7,"biped horizontal analytic reference speed limit");
        start=goal;
    }
    return curves;
}
}
int main(int argc,char** argv) {
    try {
        require(std::string(r4_mvp::admitted_model_sha256())==R5_MODEL_SHA,"biped planner model identity mismatch");
        if(argc==2&&std::string(argv[1])=="--identity"){identity(std::cout);std::cout<<'\n';return 0;}
        unsigned cycles=2;fs::path output;
        int lift=35,swing=40;
        for(int i=1;i<argc;++i) {
            const std::string key=argv[i];require(++i<argc,"option needs a value");const std::string value=argv[i];
            if(key=="--cycles") {
                require(value=="2"||value=="4"||value=="8","biped cycles must be 2, 4 or 8");cycles=std::stoul(value);
            } else if(key=="--lift-angle-deg") {
                require(value=="35"||value=="60","biped J2 lift must be 35 or 60 degrees");
                lift=std::stoi(value);
            } else if(key=="--j1-swing-deg") {
                require(value=="25"||value=="40","biped J1 swing must be 25 or 40 degrees");
                swing=std::stoi(value);
            } else if(key=="--output")output=value;
            else throw std::runtime_error("unknown biped exporter option");
        }
        require(!output.empty(),"--output required");
        require(swing!=25||lift==60,"biped J1 25 degrees requires J2 lift 60 degrees");
        r4_mvp::FrozenConfig config;config.cycles=cycles;
        const r4_mvp::Planner planner(config);planner.boundaries();
        const auto& joints=r4_mvp::logical_joints();
        const auto extrema=planner.extrema();
        r4_mvp::Axes scale{};
        for(std::size_t axis=0;axis<joints.size();++axis) {
            // Scaling both q and dq preserves the frozen J2 timing and continuity.
            scale[axis]=joints[axis].leg_joint==2?lift/config.j2_lift_deg:1.;
            require(extrema[axis].velocity_rad_s*scale[axis]<=speedLimitRadS+1e-7,"biped analytic reference speed limit");
        }
        require(config.command_interval_s==.01&&config.home_reference_s==3&&config.cycle_s==7,"frozen biped timing changed");
        const auto horizontal=swing==config.j1_swing_deg ? std::vector<angle_v18::CoordinatedCurve>{}
                                                         : horizontalCurves(planner,swing);
        const auto rows=std::llround(planner.total_s()/config.command_interval_s);
        require(rows==300+700*cycles,"unexpected frozen biped row count");
        const fs::path partial=output.string()+".partial";
        require(!fs::exists(output)&&!fs::exists(partial),"biped exporter requires a new output path");
        if(!output.parent_path().empty())fs::create_directories(output.parent_path());
        std::ofstream out(partial);require(bool(out),"cannot open biped output");out<<std::setprecision(17);
        out<<"# im6014_r4_trajectory version=R5_2-1 schema=1 rate_hz=100 model_sha256=" R5_MODEL_SHA "\n";
        out<<"t_s,phase,swing_leg";
        for(const char* suffix:{"_q_cmd_rad","_dq_cmd_rad_s","_tau_ff_nm"})
            for(const auto& joint:joints)out<<','<<joint.name<<suffix;
        for(const char* leg:{"front_left","front_right","rear_left","rear_right"})out<<','<<leg<<"_support";
        out<<'\n';
        for(long long index=0;index<rows;++index) {
            const double stamp=index*.01;const auto source=planner.sample(stamp);
            require(source.valid&&source.q_valid&&source.dq_valid,"invalid frozen biped sample");
            auto position=source.q_ref,velocity=source.dq_ref;
            if(!horizontal.empty()&&index>=300) {
                const auto half=(index-300)/350;
                const double begin=config.home_reference_s+half*v2_design::half_period+v2_design::advance_begin;
                const auto ref=horizontal.at(half).sample(std::max(0.,stamp-begin));
                for(std::size_t j1=0;j1<joints.size();j1+=4) {
                    position[j1]=ref.q[j1];
                    velocity[j1]=ref.dq[j1];
                    position[j1+2]=ref.q[j1+2];
                    velocity[j1+2]=ref.dq[j1+2];
                }
            }
            out<<stamp<<",R5_BIPED_"<<source.phase<<",-1";
            for(std::size_t axis=0;axis<joints.size();++axis) {
                const double q=position[axis]*scale[axis];
                require(std::isfinite(q)&&q>=joints[axis].minimum_rad&&q<=joints[axis].maximum_rad,
                        "biped source position limit");
                out<<','<<q;
            }
            for(std::size_t axis=0;axis<joints.size();++axis) {
                const double dq=velocity[axis]*scale[axis];
                require(std::isfinite(dq)&&std::abs(dq)<=speedLimitRadS+1e-7,"biped source speed limit");
                out<<','<<dq;
            }
            for(int j=0;j<16;++j)out<<",0";
            const bool moving=index>=300&&source.phase.find("HOLD")==std::string::npos;
            const bool a=index>=300&&((index-300)/350)%2==0;
            for(int leg=0;leg<4;++leg)out<<','<<(moving&&(a?(leg==0||leg==3):(leg==1||leg==2))?0:1);
            out<<'\n';
        }
        out.close();require(bool(out),"biped trajectory write failed");fs::rename(partial,output);
        std::ofstream meta(output.string()+".source.json");identity(meta,lift,swing);meta<<'\n';meta.close();
        require(bool(meta),"biped identity write failed");
        std::cout<<"R5_BIPED_FORWARD cycles="<<cycles<<" rows="<<rows<<" source_period_s=7 j2_lift_deg="
                 <<lift<<" j1_swing_deg="<<swing<<"; no motor/suction access\n";
        return 0;
    } catch(const std::exception& error){std::cerr<<"R5 biped export: "<<error.what()<<'\n';return 1;}
}
