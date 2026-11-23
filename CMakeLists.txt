cmake_minimum_required(VERSION 3.16)

project(quadruped_controller LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(QUADRUPED_BUILD_HW    "Build Unitree hardware backend" ON)
option(QUADRUPED_BUILD_SIM   "Build MuJoCo simulation backend" ON)
option(QUADRUPED_BUILD_TESTS "Build tests" ON)

find_package(Threads REQUIRED)
find_package(Eigen3 QUIET)

add_library(quadruped STATIC
  src/config.cpp
  src/hardware_io.cpp
  src/sim_bus.cpp
  src/logger.cpp
  src/kinematics.cpp
  src/planner.cpp
  src/controller.cpp
  src/safety.cpp
  src/fsm.cpp
)
target_include_directories(quadruped PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_link_libraries(quadruped PUBLIC Threads::Threads)
target_compile_options(quadruped PRIVATE -Wall -Wextra -Wpedantic)

if(Eigen3_FOUND)
  target_link_libraries(quadruped PUBLIC Eigen3::Eigen)
else()
  message(STATUS "Eigen3 not found: install libeigen3-dev before using types/math")
endif()

# ---- Unitree SDK: hardware_io.cpp is the only TU that includes it ----
set(UNITREE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/third_party/unitree")
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
  set(UNITREE_SDK_LIB "${UNITREE_ROOT}/lib/libUnitreeMotorSDK_Arm64.so")
else()
  set(UNITREE_SDK_LIB "${UNITREE_ROOT}/lib/libUnitreeMotorSDK_Linux64.so")
endif()

if(QUADRUPED_BUILD_HW AND EXISTS "${UNITREE_SDK_LIB}")
  add_library(UnitreeMotorSDK SHARED IMPORTED)
  set_target_properties(UnitreeMotorSDK PROPERTIES
    IMPORTED_LOCATION "${UNITREE_SDK_LIB}"
    INTERFACE_INCLUDE_DIRECTORIES "${UNITREE_ROOT}/include")
  target_link_libraries(quadruped PUBLIC UnitreeMotorSDK)
  target_compile_definitions(quadruped PUBLIC QUADRUPED_WITH_HW=1)
else()
  message(STATUS "Unitree SDK not found at ${UNITREE_SDK_LIB}; hardware backend disabled")
endif()

# ---- yaml-cpp: optional until config.cpp is implemented ----
find_package(yaml-cpp QUIET)
if(TARGET yaml-cpp)
  target_link_libraries(quadruped PUBLIC yaml-cpp)
elseif(TARGET yaml-cpp::yaml-cpp)
  target_link_libraries(quadruped PUBLIC yaml-cpp::yaml-cpp)
else()
  message(STATUS "yaml-cpp not found: install libyaml-cpp-dev before using config")
endif()

# ---- MuJoCo: optional ----
# 4.x 官方 tarball 不一定带 mujocoConfig.cmake，所以 find_package 之后还要有
# 手动 find_path/find_library 兜底；MUJOCO_PATH 可来自环境变量或 -D。
set(MUJOCO_PATH "$ENV{MUJOCO_PATH}" CACHE PATH "MuJoCo install prefix")
set(MUJOCO_LIBRARY_DIR "")
if(QUADRUPED_BUILD_SIM)
  find_package(mujoco QUIET)
  if(TARGET mujoco::mujoco)
    target_link_libraries(quadruped PUBLIC mujoco::mujoco)
    target_compile_definitions(quadruped PUBLIC QUADRUPED_WITH_SIM=1)
    message(STATUS "MuJoCo found via CMake package")
  else()
    find_path(MUJOCO_INCLUDE_DIR
      NAMES mujoco/mujoco.h
      HINTS "${MUJOCO_PATH}"
      PATH_SUFFIXES include)
    find_library(MUJOCO_LIBRARY
      NAMES mujoco
      HINTS "${MUJOCO_PATH}"
      PATH_SUFFIXES lib lib64)
    if(MUJOCO_INCLUDE_DIR AND MUJOCO_LIBRARY)
      add_library(mujoco::mujoco SHARED IMPORTED)
      set_target_properties(mujoco::mujoco PROPERTIES
        IMPORTED_LOCATION "${MUJOCO_LIBRARY}"
        INTERFACE_INCLUDE_DIRECTORIES "${MUJOCO_INCLUDE_DIR}")
      get_filename_component(MUJOCO_LIBRARY_DIR "${MUJOCO_LIBRARY}" DIRECTORY)
      target_link_libraries(quadruped PUBLIC mujoco::mujoco)
      target_compile_definitions(quadruped PUBLIC QUADRUPED_WITH_SIM=1)
      message(STATUS "MuJoCo found manually: ${MUJOCO_LIBRARY}")
    else()
      message(STATUS "MuJoCo not found; simulation backend disabled")
    endif()
  endif()
endif()

add_executable(bench_main apps/bench_main.cpp)
target_link_libraries(bench_main PRIVATE quadruped)

add_executable(robot_main apps/robot_main.cpp)
target_link_libraries(robot_main PRIVATE quadruped)

set(QUADRUPED_RPATH "$ORIGIN/../../third_party/unitree/lib")
if(MUJOCO_LIBRARY_DIR)
  list(APPEND QUADRUPED_RPATH "${MUJOCO_LIBRARY_DIR}")
endif()
set_target_properties(bench_main robot_main PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
  BUILD_RPATH "${QUADRUPED_RPATH}")

if(QUADRUPED_BUILD_TESTS)
  find_package(GTest QUIET)
  if(TARGET GTest::gtest_main)
    enable_testing()
    add_executable(test_core tests/test_core.cpp)
    target_link_libraries(test_core PRIVATE quadruped GTest::gtest_main)
    target_compile_definitions(test_core PRIVATE
      QUADRUPED_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
    add_test(NAME core COMMAND test_core)

    add_executable(test_kinematics tests/test_kinematics.cpp)
    target_link_libraries(test_kinematics PRIVATE quadruped GTest::gtest_main)
    target_compile_definitions(test_kinematics PRIVATE
      QUADRUPED_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
    add_test(NAME kinematics COMMAND test_kinematics)

    if(MUJOCO_LIBRARY_DIR)
      set_target_properties(test_core test_kinematics PROPERTIES
        BUILD_RPATH "${MUJOCO_LIBRARY_DIR}")
    endif()
  else()
    message(STATUS "GTest not found: install libgtest-dev; tests skipped")
  endif()
endif()
