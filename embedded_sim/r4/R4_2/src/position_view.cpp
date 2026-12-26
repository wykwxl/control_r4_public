// 功能与用途：在共享模型上预览冻结关节位置参考，只作运动学展示，不构成实机验证。
// Kinematic preview on the shared XML; no dynamics or hardware acceptance claim.
#include "r4_position/trajectory.hpp"
#include <mujoco/mujoco.h>
#include <GLFW/glfw3.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
namespace {bool paused=false;void key(GLFWwindow* w,int k,int,int action,int) {
  if(action!=GLFW_PRESS)return;
  if(k==GLFW_KEY_ESCAPE)glfwSetWindowShouldClose(w,1);
  if(k==GLFW_KEY_SPACE)paused=!paused;
}}
int main(int argc,char** argv) {
  try {
    bool headless=false,exitOnComplete=false,continuous=false;int cycles=8;
    for(int i=1;i<argc;++i) {
      const std::string arg=argv[i];
      if(arg=="--headless")headless=true;
      else if(arg=="--exit-on-complete")exitOnComplete=true;
      else if(arg=="--continuous")continuous=true;
      else if(arg=="--start-paused")paused=true;
      else if(arg=="--cycles"&&i+1<argc) {const std::string n=argv[++i];if(n!="2"&&n!="4"&&n!="8")throw std::runtime_error("cycles must be 2/4/8");cycles=std::stoi(n);}
      else throw std::runtime_error("Unknown preview option: "+arg);
    }
    r4_mvp::FrozenConfig config;config.cycles=cycles;r4_mvp::Planner planner(config);
    char error[2048]{};
    std::unique_ptr<mjModel,decltype(&mj_deleteModel)> model(mj_loadXML(R4_SHARED_MODEL,nullptr,error,sizeof(error)),mj_deleteModel);
    if(!model)throw std::runtime_error(error);
    std::unique_ptr<mjData,decltype(&mj_deleteData)> data(mj_makeData(model.get()),mj_deleteData);
    if(!data)throw std::runtime_error("Cannot allocate shared XML state");
    std::array<int,16> address{};
    for(int j=0;j<16;++j) {
      int id=mj_name2id(model.get(),mjOBJ_JOINT,r4_mvp::logical_joints()[j].name.c_str());
      if(id<0)throw std::runtime_error("Missing shared XML joint");
      address[j]=model->jnt_qposadr[id];
    }
    auto pose=[&](double t){const auto ref=planner.sample(t);for(int j=0;j<16;++j)data->qpos[address[j]]=ref.q_ref[j];
      mju_zero(data->qvel,model->nv);mj_forward(model.get(),data.get());
      for(int j=0;j<model->nq;++j)if(!std::isfinite(data->qpos[j]))throw std::runtime_error("Nonfinite reference pose");};
    std::cout<<"R4_2 J140_A090_J4_HOME_HOLD: kinematic reference preview; shared XML; no motor access or dynamics validation\n";
    if(headless) {for(int i=0;i<=std::lround(planner.total_s()*100);++i)pose(i*.01);std::cout<<"PASS: frozen references evaluated on shared XML\n";return 0;}
    if(!glfwInit())throw std::runtime_error("GLFW display unavailable");
    GLFWwindow* window=glfwCreateWindow(1200,800,"R4_2 J1 40deg / J4 HOME HOLD - reference preview",nullptr,nullptr);
    if(!window){glfwTerminate();throw std::runtime_error("Cannot create preview window");}
    glfwMakeContextCurrent(window);glfwSwapInterval(1);glfwSetKeyCallback(window,key);
    mjvCamera camera;mjv_defaultCamera(&camera);camera.type=mjCAMERA_FREE;camera.distance=1.7;camera.azimuth=135;camera.elevation=-25;camera.lookat[2]=.25;
    mjvOption option;mjv_defaultOption(&option);mjvScene scene;mjv_defaultScene(&scene);mjv_makeScene(model.get(),&scene,3000);
    mjrContext context;mjr_defaultContext(&context);mjr_makeContext(model.get(),&context,mjFONTSCALE_150);
    auto previous=std::chrono::steady_clock::now();double t=0;
    while(!glfwWindowShouldClose(window)) {
      const auto now=std::chrono::steady_clock::now();if(!paused)t+=std::chrono::duration<double>(now-previous).count();previous=now;
      if(t>planner.total_s()&&continuous)t=0;
      pose(std::min(t,planner.total_s()));int width,height;glfwGetFramebufferSize(window,&width,&height);mjrRect viewport{0,0,width,height};
      mjv_updateScene(model.get(),data.get(),&option,nullptr,&camera,mjCAT_ALL,&scene);mjr_render(viewport,&scene,&context);
      const auto label=std::string("KINEMATIC REFERENCE ONLY | J1 40deg | J4 HOME HOLD | t=")+std::to_string(std::min(t,planner.total_s()));
      mjr_overlay(mjFONT_NORMAL,mjGRID_TOPLEFT,viewport,label.c_str(),"Space: pause | Esc: close",&context);
      glfwSwapBuffers(window);glfwPollEvents();if(t>=planner.total_s()&&exitOnComplete)break;
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    mjr_freeContext(&context);mjv_freeScene(&scene);glfwDestroyWindow(window);glfwTerminate();return 0;
  } catch(const std::exception& e){std::cerr<<"R4_2 reference preview: "<<e.what()<<'\n';return 1;}
}
