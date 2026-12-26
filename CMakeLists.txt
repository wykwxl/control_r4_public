# 功能与用途：配置项目根构建入口，组织R4仿真、执行器及自动化测试目标。
cmake_minimum_required(VERSION 3.16)
project(control_r4 LANGUAGES CXX)
include(CTest)
add_subdirectory(embedded_sim/r4)
