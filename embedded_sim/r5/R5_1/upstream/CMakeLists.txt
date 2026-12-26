get_filename_component(CLIMBROBO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
set(VENDOR_DIR "${CLIMBROBO_ROOT}/vendor")
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
  set(ARCH lin_arm64)
else()
  set(ARCH lin_x64)
endif()

find_library(V0_R4_1_MUJOCO NAMES mujoco libmujoco.so.3.1.1
  PATHS "${VENDOR_DIR}/mujoco/${ARCH}" NO_DEFAULT_PATH)
if(NOT V0_R4_1_MUJOCO)
  message(FATAL_ERROR "Bundled MuJoCo missing for ${ARCH}")
endif()
if(NOT EXISTS "${VENDOR_DIR}/glfw/libglfw3_${ARCH}.a")
  message(FATAL_ERROR "Bundled GLFW missing for ${ARCH}")
endif()

set(V0_R4_1_MODEL_PATH
  "${CLIMBROBO_ROOT}/models/r4-1/climb_robot_r4_1_torque20.xml"
  CACHE FILEPATH "R4-1 torque20 MJCF model for the V0-R4-1 angle controller")
if(NOT EXISTS "${V0_R4_1_MODEL_PATH}")
  message(FATAL_ERROR "V0-R4-1 model not found: ${V0_R4_1_MODEL_PATH}")
endif()

add_executable(base_walk_v0_2_r4_1 src/main.cpp)
target_include_directories(base_walk_v0_2_r4_1 PRIVATE
  config "${VENDOR_DIR}/mujoco" "${VENDOR_DIR}/glfw" "${VENDOR_DIR}/eigen3")
target_compile_definitions(base_walk_v0_2_r4_1 PRIVATE
  V0_R4_1_MODEL="${V0_R4_1_MODEL_PATH}")
target_link_libraries(base_walk_v0_2_r4_1 PRIVATE
  "${V0_R4_1_MUJOCO}" "${VENDOR_DIR}/glfw/libglfw3_${ARCH}.a" pthread dl)
set_target_properties(base_walk_v0_2_r4_1 PROPERTIES
  BUILD_RPATH "${VENDOR_DIR}/mujoco/${ARCH}"
  RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")

add_test(NAME base_walk_v0_2_r4_1_model_load
  COMMAND base_walk_v0_2_r4_1 --headless --check-model)
add_test(NAME base_walk_v0_2_r4_1_static_hold
  COMMAND base_walk_v0_2_r4_1 --headless --check-static)
add_test(NAME base_walk_v0_2_r4_1_forward
  COMMAND base_walk_v0_2_r4_1 --headless --check-gait --cycles 4 --mode forward)
add_test(NAME base_walk_v0_2_r4_1_left_turn
  COMMAND base_walk_v0_2_r4_1 --headless --check-gait --cycles 8 --mode left)
add_test(NAME base_walk_v0_2_r4_1_right_turn
  COMMAND base_walk_v0_2_r4_1 --headless --check-gait --cycles 8 --mode right)
add_test(NAME base_walk_v0_2_r4_1_single_landing
  COMMAND base_walk_v0_2_r4_1 --headless --check-gait --cycles 1)
add_test(NAME base_walk_v0_2_r4_1_round_transition
  COMMAND base_walk_v0_2_r4_1 --headless --check-gait --cycles 8 --step 0.12)
add_test(NAME base_walk_v0_2_r4_1_forward_endurance
  COMMAND base_walk_v0_2_r4_1 --headless --check-gait --cycles 100)
add_test(NAME base_walk_v0_2_r4_1_fast_endurance
  COMMAND base_walk_v0_2_r4_1 --headless --check-gait --cycles 100 --step 0.10 --cycle 1.8)
add_test(NAME base_walk_v0_2_r4_1_large_stride_endurance
  COMMAND base_walk_v0_2_r4_1 --headless --check-gait --cycles 100 --step 0.14)
add_test(NAME base_walk_v0_2_r4_1_quick_swing_endurance
  COMMAND base_walk_v0_2_r4_1 --headless --check-gait --cycles 100 --step 0.14 --cycle 1.20)
add_test(NAME base_walk_v0_2_r4_1_ankle_hold_stride15
  COMMAND base_walk_v0_2_r4_1 --headless --check-gait --cycles 100 --step 0.15)
set_tests_properties(base_walk_v0_2_r4_1_model_load PROPERTIES TIMEOUT 20)
set_tests_properties(base_walk_v0_2_r4_1_static_hold PROPERTIES TIMEOUT 30)
set_tests_properties(base_walk_v0_2_r4_1_forward PROPERTIES TIMEOUT 120)
set_tests_properties(base_walk_v0_2_r4_1_left_turn PROPERTIES TIMEOUT 180)
set_tests_properties(base_walk_v0_2_r4_1_right_turn PROPERTIES TIMEOUT 180)
set_tests_properties(base_walk_v0_2_r4_1_single_landing PROPERTIES TIMEOUT 60)
set_tests_properties(base_walk_v0_2_r4_1_round_transition PROPERTIES TIMEOUT 180)
set_tests_properties(base_walk_v0_2_r4_1_forward_endurance PROPERTIES TIMEOUT 900 LABELS endurance)
set_tests_properties(base_walk_v0_2_r4_1_fast_endurance PROPERTIES TIMEOUT 900 LABELS endurance)
set_tests_properties(base_walk_v0_2_r4_1_large_stride_endurance PROPERTIES TIMEOUT 900 LABELS endurance)
set_tests_properties(base_walk_v0_2_r4_1_quick_swing_endurance PROPERTIES TIMEOUT 900 LABELS endurance)
set_tests_properties(base_walk_v0_2_r4_1_ankle_hold_stride15 PROPERTIES TIMEOUT 900 LABELS endurance)
