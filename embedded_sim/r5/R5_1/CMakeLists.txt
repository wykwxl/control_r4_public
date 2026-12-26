# 功能与用途：构建R5_1单足规划器并登记源码身份、分段控制和轨迹导出回归测试。
# The delivered planner is preserved under upstream/. The derived source adds
# export/identity hooks and an opt-in segmented forward path.
set(R5_1_IDENTITY_FILES
  src/hardware_export.hpp src/main.cpp src/segmented_planner.hpp
  upstream/config/v0_r4.hpp upstream/src/main.cpp)
set(R5_1_IDENTITIES "")
foreach(rel IN LISTS R5_1_IDENTITY_FILES)
  file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/${rel}" sha)
  string(APPEND R5_1_IDENTITIES "${rel}:${sha}\n")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/${rel}")
endforeach()
string(SHA256 R5_1_SOURCE_SHA "${R5_1_IDENTITIES}")
add_executable(r5_1_sim src/main.cpp)
target_compile_features(r5_1_sim PRIVATE cxx_std_17)
target_include_directories(r5_1_sim PRIVATE upstream/config
  "${R5_VENDOR}/mujoco" "${R5_VENDOR}/glfw" "${R5_VENDOR}/eigen3")
target_compile_definitions(r5_1_sim PRIVATE V0_R4_1_MODEL="${R5_MODEL}"
  R5_MODEL_SHA="${R5_MODEL_SHA}" R5_1_SOURCE_SHA="${R5_1_SOURCE_SHA}")
target_compile_options(r5_1_sim PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(r5_1_sim PRIVATE "${R5_MUJOCO}" "${R5_GLFW}" Threads::Threads dl)
set_target_properties(r5_1_sim PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}"
  BUILD_RPATH "${R5_VENDOR}/mujoco/${R5_ARCH}")

if(BUILD_TESTING)
  add_executable(r5_1_stage_control_test tests/stage_control_test.cpp)
  target_include_directories(r5_1_stage_control_test PRIVATE "${R5_ROOT}/controllers/r4" "${R5_ROOT}/controllers/r4/include")
  target_compile_features(r5_1_stage_control_test PRIVATE cxx_std_17)
  target_compile_definitions(r5_1_stage_control_test PRIVATE IM6014_R5_BACKEND=1 R4_MODEL_SHA="${R5_MODEL_SHA}")
  target_link_libraries(r5_1_stage_control_test PRIVATE Threads::Threads)
  add_test(NAME r5_1_stage_control COMMAND r5_1_stage_control_test)
  set_tests_properties(r5_1_stage_control PROPERTIES TIMEOUT 30)
  add_test(NAME r5_1_model COMMAND r5_1_sim --check-model)
  add_test(NAME r5_1_static COMMAND r5_1_sim --check-static)
  add_test(NAME r5_1_forward COMMAND r5_1_sim --check-gait --mode forward --cycles 4)
  add_test(NAME r5_1_left COMMAND r5_1_sim --check-gait --mode left --cycles 8)
  add_test(NAME r5_1_right COMMAND r5_1_sim --check-gait --mode right --cycles 8)
  add_test(NAME r5_1_single_landing COMMAND r5_1_sim --check-gait --cycles 1)
  add_test(NAME r5_1_round_transition COMMAND r5_1_sim --check-gait --cycles 8 --step 0.12)
  set_tests_properties(r5_1_model PROPERTIES TIMEOUT 30)
  set_tests_properties(r5_1_static PROPERTIES TIMEOUT 40)
  set_tests_properties(r5_1_forward r5_1_left r5_1_right r5_1_single_landing
    r5_1_round_transition PROPERTIES TIMEOUT 240)
  find_package(Python3 COMPONENTS Interpreter QUIET)
  if(Python3_Interpreter_FOUND)
    add_executable(r5_stage_pty_motors "${R5_ROOT}/controllers/r4/tests/pty_motors.cpp")
    target_compile_features(r5_stage_pty_motors PRIVATE cxx_std_17)
    set_target_properties(r5_stage_pty_motors PROPERTIES OUTPUT_NAME r4_pty_motors RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")
    add_test(NAME r5_1_stage_pty COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/stage_pty_test.py"
      "$<TARGET_FILE:r5ctl>" "${R5_MODEL}")
    set_tests_properties(r5_1_stage_pty PROPERTIES TIMEOUT 90)
    add_test(NAME r5_turn30_v2_pty COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/turn30_pty_test.py"
      "$<TARGET_FILE:r5ctl>" "${R5_MODEL}")
    set_tests_properties(r5_turn30_v2_pty PROPERTIES TIMEOUT 300 RUN_SERIAL TRUE)
    add_test(NAME r5_1_stage_adapter COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/staged_adapter_test.py")
    set_tests_properties(r5_1_stage_adapter PROPERTIES TIMEOUT 30)
    add_test(NAME r5_1_stage_export COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/staged_adapter_test.py"
      --binary "$<TARGET_FILE:r5_1_sim>" NativeStageExport)
    set_tests_properties(r5_1_stage_export PROPERTIES TIMEOUT 480)
    add_test(NAME r5_1_adapter_contract COMMAND "${Python3_EXECUTABLE}"
      "${CMAKE_CURRENT_SOURCE_DIR}/tests/adapter_test.py")
    set_tests_properties(r5_1_adapter_contract PROPERTIES TIMEOUT 30)
    add_test(NAME r5_1_export_contract COMMAND "${Python3_EXECUTABLE}"
      "${CMAKE_CURRENT_SOURCE_DIR}/tests/adapter_test.py" --binary "$<TARGET_FILE:r5_1_sim>" NativeExportTest)
    set_tests_properties(r5_1_export_contract PROPERTIES TIMEOUT 240)
  endif()
endif()
