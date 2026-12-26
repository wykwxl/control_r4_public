# 功能与用途：组织R4共享模型、第三方依赖、各步态仿真及共用电机执行器的构建。
cmake_minimum_required(VERSION 3.16)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  project(im6014_r4_simulation LANGUAGES CXX)
  include(CTest)
endif()

set(IM6014_R4_VERSION "R4_1" CACHE STRING "Four-legged gait release")
set_property(CACHE IM6014_R4_VERSION PROPERTY STRINGS R4_1 R4_2)
if(NOT IM6014_R4_VERSION MATCHES "^R4_[12]$")
  message(FATAL_ERROR "Unknown R4 release: ${IM6014_R4_VERSION}. Select R4_1 or R4_2.")
endif()

# Both gait releases share the same model and pinned dependencies.
set(R4_VENDOR_DIR "${CMAKE_CURRENT_SOURCE_DIR}/vendor" CACHE PATH "Pinned MuJoCo, GLFW and Eigen directory")
set(R4_MODEL_DIR "${CMAKE_CURRENT_SOURCE_DIR}/models")
set(R4_DEFAULT_MODEL "${R4_MODEL_DIR}/climb_robot_r4_torque20.xml")
if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
  message(FATAL_ERROR "R4 uses bundled Linux libraries. On Windows, build in WSL Ubuntu.")
endif()
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64|ARM64)$")
  set(R4_ARCH lin_arm64)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|amd64|AMD64)$")
  set(R4_ARCH lin_x64)
else()
  message(FATAL_ERROR "R4 uses the bundled Linux x86_64/arm64 libraries. On Windows, build in WSL Ubuntu.")
endif()
set(R4_MUJOCO_LIBRARY "${R4_VENDOR_DIR}/mujoco/${R4_ARCH}/libmujoco.so.3.1.1")
set(R4_GLFW_LIBRARY "${R4_VENDOR_DIR}/glfw/libglfw3_${R4_ARCH}.a")
foreach(required "${R4_MUJOCO_LIBRARY}" "${R4_GLFW_LIBRARY}"
    "${R4_VENDOR_DIR}/mujoco/mujoco/mujoco.h"
    "${R4_VENDOR_DIR}/glfw/GLFW/glfw3.h"
    "${R4_VENDOR_DIR}/eigen3/Eigen/Dense" "${R4_DEFAULT_MODEL}")
  if(NOT EXISTS "${required}")
    message(FATAL_ERROR "Missing R4 dependency or model: ${required}")
  endif()
endforeach()
file(SHA256 "${R4_DEFAULT_MODEL}" R4_MODEL_SHA)
string(TOLOWER "${IM6014_R4_VERSION}" R4_PREFIX)
get_filename_component(R4_WORKSPACE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
add_subdirectory("${IM6014_R4_VERSION}")
target_compile_definitions(${R4_PREFIX}_sim PRIVATE R4_MODEL_SHA="${R4_MODEL_SHA}")

if(BUILD_TESTING)
  find_package(Python3 COMPONENTS Interpreter QUIET)
  if(Python3_Interpreter_FOUND)
    add_test(NAME ${R4_PREFIX}_release_isolation COMMAND "${Python3_EXECUTABLE}"
      "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_release.py")
    set_tests_properties(${R4_PREFIX}_release_isolation PROPERTIES TIMEOUT 20)
  endif()
endif()

add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../../controllers/r4" "${CMAKE_CURRENT_BINARY_DIR}/hardware")
