#include "r4_position/trajectory.hpp"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
int main(int argc,char**argv){try{
 if(argc!=3||std::string(argv[1])!="--preview"){std::cout<<"READY_FOR_HARDWARE_INTEGRATION; OFFLINE ONLY\nUsage: r4_offline_preview --preview NEW_CSV\nNo motor backend, no automatic START, no hardware transport.\n";return argc==1?0:1;}
 std::filesystem::path out=argv[2];if(std::filesystem::exists(out))throw std::runtime_error("Refuse existing output");r4_mvp::Planner p;std::ofstream f(out);if(!f)throw std::runtime_error("Cannot create preview");f<<std::setprecision(17)<<"time_s,sequence";for(auto&j:r4_mvp::logical_joints())f<<','<<j.name<<"_q_target_rad";f<<'\n';
 for(std::uint64_t i=0;i<5900;++i){auto q=p.sample(double(i)*.01);f<<double(i*10)*.001<<','<<i;for(double x:q.q_ref)f<<','<<x;f<<'\n';}
 if(!f)throw std::runtime_error("Preview write failed");std::cout<<"OFFLINE logical-radian preview: 5900 synchronized16-axis samples, no motor commands sent\n";return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 2;}}
