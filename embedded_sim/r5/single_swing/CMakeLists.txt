# 功能与用途：独立构建随单足摆动推进机身的70°规划器，保持原R5_1目标及源码身份。
set(SINGLE_SWING_IDENTITY_FILES
  src/hardware_export.hpp src/main.cpp src/segmented_planner.hpp config/v0_r4.hpp
  ../R5_1/upstream/config/v0_r4.hpp ../R5_1/upstream/src/main.cpp)
set(SINGLE_SWING_IDENTITIES "")
foreach(rel IN LISTS SINGLE_SWING_IDENTITY_FILES)
  file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/${rel}" sha)
  string(APPEND SINGLE_SWING_IDENTITIES "${rel}:${sha}\n")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/${rel}")
endforeach()
string(SHA256 SINGLE_SWING_SOURCE_SHA "${SINGLE_SWING_IDENTITIES}")
add_executable(r5_single_swing_sim src/main.cpp)
target_compile_features(r5_single_swing_sim PRIVATE cxx_std_17)
target_include_directories(r5_single_swing_sim PRIVATE config
  "${R5_VENDOR}/mujoco" "${R5_VENDOR}/glfw" "${R5_VENDOR}/eigen3")
# Keep the delivered source bytes and its existing export-identity macro.
target_compile_definitions(r5_single_swing_sim PRIVATE V0_R4_1_MODEL="${R5_MODEL}"
  R5_MODEL_SHA="${R5_MODEL_SHA}" R5_1_SOURCE_SHA="${SINGLE_SWING_SOURCE_SHA}")
target_compile_options(r5_single_swing_sim PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(r5_single_swing_sim PRIVATE "${R5_MUJOCO}" "${R5_GLFW}" Threads::Threads dl)
set_target_properties(r5_single_swing_sim PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}"
  BUILD_RPATH "${R5_VENDOR}/mujoco/${R5_ARCH}")
if(BUILD_TESTING)
  find_package(Python3 COMPONENTS Interpreter QUIET)
  if(Python3_Interpreter_FOUND)
    add_test(NAME r5_single_swing_adapter
      COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/adapter_test.py")
    add_test(NAME r5_single_swing_export
      COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/export_test.py"
        --binary "$<TARGET_FILE:r5_single_swing_sim>")
    set_tests_properties(r5_single_swing_adapter PROPERTIES TIMEOUT 30)
    set_tests_properties(r5_single_swing_export PROPERTIES TIMEOUT 180)
  endif()
endif()
