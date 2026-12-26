# 功能与用途：复用既有冻结规划库，构建独立双足分段导出程序及电机、吸盘和协调器契约测试。
# Reuse the admitted planner library; keep existing exporter/cache identities intact.
set(R5_BIPED_PLANNER_FILES LICENSE NOTICE include/r4_position/trajectory.hpp src/trajectory.cpp
  src/frozen/angle_v1/config.hpp src/frozen/angle_v1/quintic.hpp src/frozen/angle_v18/plan.hpp
  src/frozen/backward_plan.hpp src/frozen/coordinated_curve.hpp src/frozen/frozen_tables.hpp
  src/frozen/r4_admission.hpp src/frozen/study_plan.hpp src/frozen/v2_design.hpp)
set(R5_BIPED_ID_FILES src/export.cpp)
foreach(rel IN LISTS R5_BIPED_PLANNER_FILES)
  list(APPEND R5_BIPED_ID_FILES "planner/${rel}")
endforeach()
list(SORT R5_BIPED_ID_FILES)
set(R5_BIPED_IDENTITIES "")
foreach(rel IN LISTS R5_BIPED_ID_FILES)
  if(rel MATCHES "^planner/")
    string(REGEX REPLACE "^planner/" "" upstream_rel "${rel}")
    set(source "${CMAKE_CURRENT_SOURCE_DIR}/../R5_2-1/upstream/${upstream_rel}")
  else()
    set(source "${CMAKE_CURRENT_SOURCE_DIR}/${rel}")
  endif()
  file(SHA256 "${source}" sha)
  string(APPEND R5_BIPED_IDENTITIES "${rel}:${sha}\n")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${source}")
endforeach()
string(SHA256 R5_BIPED_SOURCE_SHA "${R5_BIPED_IDENTITIES}")
add_executable(r5_biped_export src/export.cpp)
target_include_directories(r5_biped_export SYSTEM PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/../R5_2-1/upstream/src/frozen")
target_link_libraries(r5_biped_export PRIVATE r5_2_1_profile)
target_compile_features(r5_biped_export PRIVATE cxx_std_17)
target_compile_options(r5_biped_export PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(r5_biped_export PRIVATE R5_MODEL_SHA="${R5_MODEL_SHA}"
  R5_BIPED_SOURCE_SHA="${R5_BIPED_SOURCE_SHA}")
set_target_properties(r5_biped_export PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")
if(BUILD_TESTING)
  add_executable(r5_biped_stage_control_test tests/stage_control_test.cpp)
  target_include_directories(r5_biped_stage_control_test PRIVATE "${R5_ROOT}/controllers/r4" "${R5_ROOT}/controllers/r4/include")
  target_compile_features(r5_biped_stage_control_test PRIVATE cxx_std_17)
  target_compile_definitions(r5_biped_stage_control_test PRIVATE IM6014_R5_BACKEND=1 R4_MODEL_SHA="${R5_MODEL_SHA}")
  target_link_libraries(r5_biped_stage_control_test PRIVATE Threads::Threads)
  add_test(NAME r5_biped_stage_control COMMAND r5_biped_stage_control_test)
  set_tests_properties(r5_biped_stage_control PROPERTIES TIMEOUT 15)
  find_package(Python3 COMPONENTS Interpreter QUIET)
  if(Python3_Interpreter_FOUND)
    add_test(NAME r5_biped_adapter COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/contracts_test.py")
    add_test(NAME r5_biped_export COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/contracts_test.py"
      --binary "$<TARGET_FILE:r5_biped_export>" NativeExport)
    set_tests_properties(r5_biped_adapter r5_biped_export PROPERTIES TIMEOUT 60)
    add_test(NAME r5_biped_suction COMMAND "${CMAKE_COMMAND}" -E env
      "PYTHONPATH=${R5_ROOT}/suction/src:${R5_ROOT}"
      "${Python3_EXECUTABLE}" -m unittest discover -s "${R5_ROOT}/suction/tests" -p test_biped_stage_control.py)
    add_test(NAME r5_biped_combined COMMAND "${CMAKE_COMMAND}" -E env
      "PYTHONPATH=${R5_ROOT}/suction/src:${R5_ROOT}"
      "${Python3_EXECUTABLE}" -m unittest discover -s "${R5_ROOT}/coordination/tests" -p test_biped.py)
    set_tests_properties(r5_biped_suction r5_biped_combined PROPERTIES TIMEOUT 60)
  endif()
endif()
