# 功能与用途：构建共用R4执行器及可选控制、协议、假电机和维护工具回归测试。
add_executable(r4ctl main.cpp)
find_package(Threads REQUIRED)
target_link_libraries(r4ctl PRIVATE Threads::Threads)
target_compile_features(r4ctl PRIVATE cxx_std_17)
target_include_directories(r4ctl PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
  "${CMAKE_CURRENT_SOURCE_DIR}/../../src")
target_compile_definitions(r4ctl PRIVATE R4_MODEL_SHA="${R4_MODEL_SHA}" R4_RELEASE_NAME="${IM6014_R4_VERSION}")
target_compile_options(r4ctl PRIVATE -Wall -Wextra -Wpedantic)
set_target_properties(r4ctl PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")
if(BUILD_TESTING)
  add_executable(r4_cycle_timing_test tests/cycle_timing_test.cpp)
  target_compile_features(r4_cycle_timing_test PRIVATE cxx_std_17)
  target_compile_options(r4_cycle_timing_test PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME ${R4_PREFIX}_hardware_cycle_timing COMMAND r4_cycle_timing_test)
  set_tests_properties(${R4_PREFIX}_hardware_cycle_timing PROPERTIES TIMEOUT 10)
  add_executable(r4_scheduler_trial_test tests/scheduler_trial_test.cpp)
  target_compile_features(r4_scheduler_trial_test PRIVATE cxx_std_17)
  target_link_libraries(r4_scheduler_trial_test PRIVATE Threads::Threads)
  target_compile_options(r4_scheduler_trial_test PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME ${R4_PREFIX}_hardware_scheduler_trial COMMAND r4_scheduler_trial_test)
  set_tests_properties(${R4_PREFIX}_hardware_scheduler_trial PROPERTIES TIMEOUT 10)
  add_executable(r4_async_csv_test tests/async_csv_test.cpp)
  target_compile_features(r4_async_csv_test PRIVATE cxx_std_17)
  target_link_libraries(r4_async_csv_test PRIVATE Threads::Threads)
  target_compile_options(r4_async_csv_test PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME ${R4_PREFIX}_hardware_async_csv COMMAND r4_async_csv_test)
  set_tests_properties(${R4_PREFIX}_hardware_async_csv PROPERTIES TIMEOUT 15)
endif()
if(BUILD_TESTING AND Python3_Interpreter_FOUND)
  add_executable(r4_support_control_test tests/support_control_test.cpp)
  target_compile_features(r4_support_control_test PRIVATE cxx_std_17)
  target_include_directories(r4_support_control_test PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/include")
  target_compile_definitions(r4_support_control_test PRIVATE R4_MODEL_SHA="${R4_MODEL_SHA}")
  target_link_libraries(r4_support_control_test PRIVATE Threads::Threads)
  set_target_properties(r4_support_control_test PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")
  add_dependencies(r4ctl r4_support_control_test)
  add_test(NAME ${R4_PREFIX}_hardware_support_control COMMAND "$<TARGET_FILE:r4_support_control_test>")
  add_test(NAME ${R4_PREFIX}_hardware_support_report COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_SOURCE_DIR}/tests/support_report_test.py")
  add_test(NAME ${R4_PREFIX}_hardware_joint_diagnostic COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_SOURCE_DIR}/tests/joint_diagnostic_test.py")
  add_test(NAME ${R4_PREFIX}_hardware_antifold_reference COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_SOURCE_DIR}/../../embedded_sim/r4/R4_2/R4_2-1/test_adapter.py")
  set_tests_properties(${R4_PREFIX}_hardware_support_control ${R4_PREFIX}_hardware_support_report ${R4_PREFIX}_hardware_joint_diagnostic PROPERTIES TIMEOUT 20)
  add_executable(r4_pty_motors tests/pty_motors.cpp)
  target_compile_features(r4_pty_motors PRIVATE cxx_std_17)
  target_compile_options(r4_pty_motors PRIVATE -Wall -Wextra -Wpedantic)
  set_target_properties(r4_pty_motors PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")
  # The launcher's existing r4ctl build target also prepares the test fixture.
  # The helper is a separate executable and is never linked into r4ctl.
  add_dependencies(r4ctl r4_pty_motors)
  add_test(NAME ${R4_PREFIX}_hardware_pty COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_SOURCE_DIR}/tests/pty_test.py" "$<TARGET_FILE:r4ctl>" "${R4_DEFAULT_MODEL}")
  set_tests_properties(${R4_PREFIX}_hardware_pty PROPERTIES TIMEOUT 120
    ENVIRONMENT "IM6014_R4_VERSION=${IM6014_R4_VERSION}")
  add_test(NAME ${R4_PREFIX}_hardware_setup COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_SOURCE_DIR}/tests/setup_test.py")
  set_tests_properties(${R4_PREFIX}_hardware_setup PROPERTIES TIMEOUT 20
    ENVIRONMENT "IM6014_R4_VERSION=${IM6014_R4_VERSION}")
  if(IM6014_R4_VERSION STREQUAL "R4_1")
    add_test(NAME r4_1_rear_diagnostic COMMAND "${Python3_EXECUTABLE}"
      "${CMAKE_CURRENT_SOURCE_DIR}/tests/rear_diagnostic_test.py")
    set_tests_properties(r4_1_rear_diagnostic PROPERTIES TIMEOUT 20)
    add_test(NAME r4_stationary_diagnostic COMMAND "${Python3_EXECUTABLE}"
      "${CMAKE_CURRENT_SOURCE_DIR}/tests/stationary_diagnostic_test.py")
    set_tests_properties(r4_stationary_diagnostic PROPERTIES TIMEOUT 40)
  endif()
endif()
