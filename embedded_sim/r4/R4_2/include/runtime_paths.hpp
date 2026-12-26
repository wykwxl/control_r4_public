// 功能与用途：向R4_2离线程序提供编译时绑定的工程目录、共享模型及参考表路径。
#pragma once
#include <filesystem>
#include <string>
namespace r4runtime {
inline const std::string& root() { static const std::string p=R4_2_SOURCE_DIR; return p; }
inline const std::string& model() { static const std::string p=R4_SHARED_MODEL; return p; }
inline const std::string& workspace() { static const std::string p=R4_WORKSPACE_DIR; return p; }
}
#define ANGLE_PROJECT_ROOT (::r4runtime::root().c_str())
#define ANGLE_DEFAULT_MODEL (::r4runtime::model().c_str())
