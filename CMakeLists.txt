cmake_minimum_required(VERSION 3.16)

project(quadruped_controller LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(QUADRUPED_BUILD_HW  "Build Unitree hardware backend" ON)
option(QUADRUPED_BUILD_SIM "Build MuJoCo simulation backend" ON)
option(QUADRUPED_BUILD_MPC_SOLVER "Build the MPC solver and simulation modes with OSQP 1.x" OFF)

find_package(Threads REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(quadruped
  src/config.cpp
  src/unitree_bus.cpp
  src/sim_bus.cpp
  src/kinematics.cpp
  src/planner.cpp
  src/controller.cpp
  src/state_estimator.cpp
  src/mpc.cpp
  src/mpc_osqp.cpp
  src/main.cpp
)
target_include_directories(quadruped PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_link_libraries(quadruped PRIVATE Threads::Threads Eigen3::Eigen)
target_compile_options(quadruped PRIVATE -Wall -Wextra -Wpedantic)

if(QUADRUPED_BUILD_MPC_SOLVER)
  find_package(osqp CONFIG REQUIRED)
  target_sources(quadruped PRIVATE src/mpc_stand.cpp src/mpc_trot.cpp)
  target_compile_definitions(quadruped PRIVATE QUADRUPED_WITH_OSQP=1)
  if(TARGET osqp::osqpstatic)
    target_link_libraries(quadruped PRIVATE osqp::osqpstatic)
  else()
    target_link_libraries(quadruped PRIVATE osqp::osqp)
  endif()
endif()

# Unitree SDK：只有 unitree_bus.cpp 包含它。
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
    INTERFACE_INCLUDE_DIRECTORIES "${UNITREE_ROOT}/include"
    INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "${UNITREE_ROOT}/include")
  target_link_libraries(quadruped PRIVATE UnitreeMotorSDK)
  target_compile_definitions(quadruped PRIVATE QUADRUPED_WITH_HW=1)
else()
  message(STATUS "Unitree SDK not found; hardware backend disabled")
endif()

# MuJoCo：官方 tarball 可能没有 cmake config，手动 find 兜底。
set(MUJOCO_PATH "$ENV{MUJOCO_PATH}" CACHE PATH "MuJoCo install prefix")
set(MUJOCO_LIBRARY_DIR "")
if(QUADRUPED_BUILD_SIM)
  find_package(mujoco QUIET)
  if(TARGET mujoco::mujoco)
    target_link_libraries(quadruped PRIVATE mujoco::mujoco)
    target_compile_definitions(quadruped PRIVATE QUADRUPED_WITH_SIM=1)
  else()
    find_path(MUJOCO_INCLUDE_DIR NAMES mujoco/mujoco.h HINTS "${MUJOCO_PATH}"
      PATH_SUFFIXES include)
    find_library(MUJOCO_LIBRARY NAMES mujoco HINTS "${MUJOCO_PATH}"
      PATH_SUFFIXES lib lib64)
    if(MUJOCO_INCLUDE_DIR AND MUJOCO_LIBRARY)
      add_library(mujoco::mujoco SHARED IMPORTED)
      set_target_properties(mujoco::mujoco PROPERTIES
        IMPORTED_LOCATION "${MUJOCO_LIBRARY}"
        INTERFACE_INCLUDE_DIRECTORIES "${MUJOCO_INCLUDE_DIR}")
      get_filename_component(MUJOCO_LIBRARY_DIR "${MUJOCO_LIBRARY}" DIRECTORY)
      target_link_libraries(quadruped PRIVATE mujoco::mujoco)
      target_compile_definitions(quadruped PRIVATE QUADRUPED_WITH_SIM=1)
      message(STATUS "MuJoCo: ${MUJOCO_LIBRARY}")
    else()
      message(STATUS "MuJoCo not found; simulation backend disabled")
    endif()
  endif()

  # --view 需要 GLFW + OpenGL；没有也允许 headless sim。
  find_package(glfw3 QUIET)
  find_package(OpenGL QUIET)
  if(TARGET glfw)
    target_link_libraries(quadruped PRIVATE glfw)
    set(QUADRUPED_HAVE_GLFW TRUE)
  else()
    find_library(GLFW_LIBRARY NAMES glfw glfw3)
    if(GLFW_LIBRARY)
      target_link_libraries(quadruped PRIVATE ${GLFW_LIBRARY})
      set(QUADRUPED_HAVE_GLFW TRUE)
    endif()
  endif()
  if(QUADRUPED_HAVE_GLFW AND OpenGL_FOUND)
    target_link_libraries(quadruped PRIVATE OpenGL::GL)
    target_compile_definitions(quadruped PRIVATE QUADRUPED_WITH_GLFW=1)
  endif()
endif()

set(QUADRUPED_RPATH "$ORIGIN/../../third_party/unitree/lib")
if(MUJOCO_LIBRARY_DIR)
  list(APPEND QUADRUPED_RPATH "${MUJOCO_LIBRARY_DIR}")
endif()
set_target_properties(quadruped PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
  BUILD_RPATH "${QUADRUPED_RPATH}")
