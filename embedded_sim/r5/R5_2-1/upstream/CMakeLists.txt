cmake_minimum_required(VERSION 3.16)
project(R4_1_BaseWalk_V1_1 LANGUAGES CXX)

get_filename_component(CLIMBROBO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
set(VENDOR_DIR "${CLIMBROBO_ROOT}/vendor")
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
 set(R41_TELEOP_ARCH lin_arm64)
else()
 set(R41_TELEOP_ARCH lin_x64)
endif()
find_library(R41_TELEOP_MUJOCO NAMES mujoco libmujoco.so.3.1.1
 PATHS "${VENDOR_DIR}/mujoco/${R41_TELEOP_ARCH}" NO_DEFAULT_PATH)
if(NOT R41_TELEOP_MUJOCO)
 message(FATAL_ERROR "Bundled MuJoCo missing for ${R41_TELEOP_ARCH}")
endif()
set(R41_TELEOP_GLFW "${VENDOR_DIR}/glfw/libglfw3_${R41_TELEOP_ARCH}.a")
if(NOT EXISTS "${R41_TELEOP_GLFW}")
 message(FATAL_ERROR "Bundled GLFW missing for ${R41_TELEOP_ARCH}")
endif()
set(R41_TELEOP_MODEL_PATH
 "${CLIMBROBO_ROOT}/models/r4-1/climb_robot_r4_1_torque20.xml"
 CACHE FILEPATH "R4-1 MuJoCo model used by keyboard visualization")
if(NOT EXISTS "${R41_TELEOP_MODEL_PATH}")
 message(FATAL_ERROR "R4-1 MuJoCo model not found: ${R41_TELEOP_MODEL_PATH}")
endif()

add_library(r4_1_position STATIC src/trajectory.cpp src/integration.cpp src/teleop.cpp)
target_compile_features(r4_1_position PUBLIC cxx_std_17)
target_include_directories(r4_1_position PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> PRIVATE src/frozen)
if(MSVC)
 target_compile_options(r4_1_position PRIVATE /utf-8 /permissive-)
endif()
add_executable(r4_1_offline_preview examples/offline_preview.cpp)
target_link_libraries(r4_1_offline_preview PRIVATE r4_1_position)
add_executable(r4_1_keyboard_teleop examples/keyboard_sim.cpp)
target_include_directories(r4_1_keyboard_teleop PRIVATE
 "${VENDOR_DIR}/mujoco" "${VENDOR_DIR}/glfw")
target_compile_definitions(r4_1_keyboard_teleop PRIVATE
 R41_TELEOP_MODEL="${R41_TELEOP_MODEL_PATH}")
target_link_libraries(r4_1_keyboard_teleop PRIVATE r4_1_position
 "${R41_TELEOP_MUJOCO}" "${R41_TELEOP_GLFW}" pthread dl)
set_target_properties(r4_1_keyboard_teleop PROPERTIES
 BUILD_RPATH "${VENDOR_DIR}/mujoco/${R41_TELEOP_ARCH}")
add_executable(r4_1_keyboard_mock examples/keyboard_teleop.cpp)
target_link_libraries(r4_1_keyboard_mock PRIVATE r4_1_position)
include(CTest)
if(BUILD_TESTING)
 add_executable(r4_1_offline_tests tests/offline_tests.cpp)
 target_link_libraries(r4_1_offline_tests PRIVATE r4_1_position)
 add_test(NAME r4_1_frozen_trajectory_and_mock_gates COMMAND r4_1_offline_tests "${CMAKE_CURRENT_SOURCE_DIR}/reference/frozen_C_position_commands_100hz.csv" "${CMAKE_CURRENT_SOURCE_DIR}/configs/motor_mapping_UNCALIBRATED.csv")
 add_executable(r4_1_teleop_tests tests/teleop_tests.cpp)
 target_link_libraries(r4_1_teleop_tests PRIVATE r4_1_position)
 add_test(NAME r4_1_keyboard_motion_modes COMMAND r4_1_teleop_tests)
 set(R4_BACKWARD_REFERENCE
  "${CMAKE_CURRENT_SOURCE_DIR}/../R4_J1_40_J4_Hold_Backward_Position_V1/reference/backward_V1_position_commands_100hz.csv")
 if(EXISTS "${R4_BACKWARD_REFERENCE}")
  add_executable(r4_1_backward_reference_tests tests/backward_reference_tests.cpp)
  target_link_libraries(r4_1_backward_reference_tests PRIVATE r4_1_position)
  add_test(NAME r4_1_keyboard_backward_matches_source
   COMMAND r4_1_backward_reference_tests "${R4_BACKWARD_REFERENCE}")
 else()
  message(WARNING "Backward V1 source reference not found; exact comparison test disabled")
 endif()
 add_test(NAME r4_1_keyboard_visualization_model_load COMMAND r4_1_keyboard_teleop
  --headless --seconds 0.1 --mode hold)
 add_test(NAME r4_1_keyboard_left_turn_dynamics COMMAND r4_1_keyboard_teleop
  --headless --seconds 75 --mode left --turn-degrees 90 --check-turn)
 add_test(NAME r4_1_keyboard_right_turn_dynamics COMMAND r4_1_keyboard_teleop
  --headless --seconds 75 --mode right --turn-degrees 90 --check-turn)
 add_test(NAME r4_1_keyboard_backward_dynamics COMMAND r4_1_keyboard_teleop
  --headless --seconds 28 --mode backward --check-backward)
endif()
