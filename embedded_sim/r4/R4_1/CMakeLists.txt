# 功能与用途：构建R4_1单足仿真与轨迹导出程序，绑定共享模型和步态参数。
add_executable(r4_1_sim src/main.cpp)
target_compile_features(r4_1_sim PRIVATE cxx_std_17)
target_include_directories(r4_1_sim PRIVATE config
  "${R4_VENDOR_DIR}/mujoco" "${R4_VENDOR_DIR}/glfw" "${R4_VENDOR_DIR}/eigen3")
target_compile_definitions(r4_1_sim PRIVATE
  V0_R4_MODEL="${R4_DEFAULT_MODEL}" R4_RELEASE_NAME="R4_1")
target_compile_options(r4_1_sim PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(r4_1_sim PRIVATE "${R4_MUJOCO_LIBRARY}" "${R4_GLFW_LIBRARY}" pthread dl)
set_target_properties(r4_1_sim PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}"
  BUILD_RPATH "${R4_VENDOR_DIR}/mujoco/${R4_ARCH}")

if(BUILD_TESTING)
  foreach(torque 10 15 20)
    add_test(NAME r4_1_model_torque${torque} COMMAND r4_1_sim --check-model
      --model "${R4_MODEL_DIR}/climb_robot_r4_torque${torque}.xml")
    set_tests_properties(r4_1_model_torque${torque} PROPERTIES TIMEOUT 30)
  endforeach()
  add_test(NAME r4_1_static COMMAND r4_1_sim --check-static)
  add_test(NAME r4_1_gait_single_landing COMMAND r4_1_sim --check-gait --cycles 1)
  add_test(NAME r4_1_gait_one_round COMMAND r4_1_sim --check-gait --cycles 4)
  add_test(NAME r4_1_gait_round_transition COMMAND r4_1_sim --check-gait --cycles 8)
  add_test(NAME r4_1_gait_round_transition_step12 COMMAND r4_1_sim --check-gait --cycles 8 --step 0.12)
  set_tests_properties(r4_1_static PROPERTIES TIMEOUT 40)
  set_tests_properties(r4_1_gait_single_landing r4_1_gait_one_round
    r4_1_gait_round_transition r4_1_gait_round_transition_step12 PROPERTIES TIMEOUT 120)
  option(R4_ENABLE_ENDURANCE_TESTS "Also test 100 sequential leg swings" OFF)
  if(R4_ENABLE_ENDURANCE_TESTS)
    add_test(NAME r4_1_endurance COMMAND r4_1_sim --check-gait --cycles 100)
    set_tests_properties(r4_1_endurance PROPERTIES TIMEOUT 600 LABELS endurance)
  endif()
endif()
