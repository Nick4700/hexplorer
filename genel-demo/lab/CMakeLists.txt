cmake_minimum_required(VERSION 3.16)
project(hexlab LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# MuJoCo: point MUJOCO_DIR at a folder with include/mujoco/ and lib/libmujoco.so*
# (a release from github.com/google-deepmind/mujoco, or the files inside the MuJoCo python package).
set(MUJOCO_DIR "" CACHE PATH "MuJoCo folder with include/ and libmujoco.so*")
file(GLOB _mj_guess "$ENV{HOME}/venvs/mujoco/lib/python3*/site-packages/mujoco")
find_path(MUJOCO_INCLUDE mujoco/mujoco.h HINTS ${MUJOCO_DIR}/include ${_mj_guess}/include REQUIRED)
find_library(MUJOCO_LIB NAMES mujoco libmujoco.so.4.1.0 libmujoco.so.3 HINTS ${MUJOCO_DIR}/lib ${MUJOCO_DIR} ${_mj_guess} REQUIRED)
if(NOT MUJOCO_LIB)
  file(GLOB MUJOCO_LIB ${MUJOCO_DIR}/lib/libmujoco.so* ${_mj_guess}/libmujoco.so*)
  list(GET MUJOCO_LIB 0 MUJOCO_LIB)
endif()
message(STATUS "MuJoCo: ${MUJOCO_INCLUDE}  ${MUJOCO_LIB}")

include(FetchContent)
find_package(yaml-cpp QUIET)
if(NOT yaml-cpp_FOUND)
  FetchContent_Declare(yaml-cpp GIT_REPOSITORY https://github.com/jbeder/yaml-cpp.git GIT_TAG master GIT_SHALLOW TRUE)
  set(YAML_CPP_BUILD_TESTS OFF CACHE BOOL "" FORCE)
  set(YAML_CPP_BUILD_TOOLS OFF CACHE BOOL "" FORCE)
  set(CMAKE_POLICY_VERSION_MINIMUM 3.5)
  FetchContent_MakeAvailable(yaml-cpp)
endif()

FetchContent_Declare(httplib GIT_REPOSITORY https://github.com/yhirose/cpp-httplib.git GIT_TAG v0.18.3 GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(httplib)

# The repo root (where geometry/ lives); hexlab uses it unless HX_ROOT is set.
get_filename_component(HEXLAB_REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)

add_library(hexlab_core STATIC src/robot_spec.cpp src/gait.cpp src/scenario.cpp src/lab.cpp src/prices.cpp src/web_params.cpp src/design.cpp src/yaml_check.cpp)
target_include_directories(hexlab_core PUBLIC src ${MUJOCO_INCLUDE})
target_link_libraries(hexlab_core PUBLIC yaml-cpp ${MUJOCO_LIB})
target_compile_options(hexlab_core PRIVATE -Wall -Wextra)

add_executable(hexlab src/main.cpp src/server.cpp)
target_link_libraries(hexlab PRIVATE hexlab_core httplib::httplib)
find_package(Threads REQUIRED)
target_link_libraries(hexlab PRIVATE Threads::Threads)
target_compile_definitions(hexlab PRIVATE HEXLAB_REPO_ROOT="${HEXLAB_REPO_ROOT}"
                                          HEXLAB_WEB_DIR="${CMAKE_CURRENT_SOURCE_DIR}/web"
                                          HEXLAB_SCENARIOS="${CMAKE_CURRENT_SOURCE_DIR}/scenarios")

enable_testing()
find_package(GTest REQUIRED)
foreach(t test_robot_spec test_gait test_lab test_web test_design test_yaml)
  if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/test/${t}.cpp)
    add_executable(${t} test/${t}.cpp)
    target_link_libraries(${t} PRIVATE hexlab_core GTest::gtest_main)
    target_compile_definitions(${t} PRIVATE HEXLAB_REPO_ROOT="${HEXLAB_REPO_ROOT}"
                                            HEXLAB_SCENARIOS="${CMAKE_CURRENT_SOURCE_DIR}/scenarios")
    add_test(NAME ${t} COMMAND ${t})
  endif()
endforeach()
