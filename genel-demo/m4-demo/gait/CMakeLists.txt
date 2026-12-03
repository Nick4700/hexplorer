cmake_minimum_required(VERSION 3.16)
project(hexplorer_m4_demo LANGUAGES C CXX)

set(CMAKE_C_STANDARD 17)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 17) # GoogleTest itself needs C++17; the library is plain C17
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# geometry.yaml (read only) -> generated C header in the build folder
find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(GEN_DIR ${CMAKE_CURRENT_BINARY_DIR}/generated)
add_custom_command(
  OUTPUT ${GEN_DIR}/hx_geometry.h
  COMMAND ${CMAKE_COMMAND} -E make_directory ${GEN_DIR}
  COMMAND Python3::Interpreter ${CMAKE_CURRENT_SOURCE_DIR}/tools/gen_geometry.py
          ${CMAKE_CURRENT_SOURCE_DIR}/geometry.yaml ${GEN_DIR}/hx_geometry.h
  DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/tools/gen_geometry.py ${CMAKE_CURRENT_SOURCE_DIR}/geometry.yaml
  COMMENT "Generating hx_geometry.h from geometry.yaml")
add_custom_target(hx_geometry_header DEPENDS ${GEN_DIR}/hx_geometry.h)

add_library(hexplorer_motion STATIC src/kinematics.c)
add_dependencies(hexplorer_motion hx_geometry_header)
target_include_directories(hexplorer_motion PUBLIC include ${GEN_DIR})
target_compile_options(hexplorer_motion PRIVATE -Wall -Wextra)
target_link_libraries(hexplorer_motion PUBLIC m)

# Same C code as a shared library, so the Python plots and animation call the real IK
add_library(hexplorer_motion_shared SHARED src/kinematics.c)
set_target_properties(hexplorer_motion_shared PROPERTIES OUTPUT_NAME hexplorer_motion)
add_dependencies(hexplorer_motion_shared hx_geometry_header)
target_include_directories(hexplorer_motion_shared PUBLIC include ${GEN_DIR})
target_link_libraries(hexplorer_motion_shared PUBLIC m)

enable_testing()
find_package(GTest REQUIRED)
add_executable(test_kinematics test/test_kinematics.cpp)
target_link_libraries(test_kinematics PRIVATE hexplorer_motion GTest::gtest_main)
target_compile_definitions(test_kinematics PRIVATE HX_TEST_VECTORS="${CMAKE_CURRENT_SOURCE_DIR}/data/ik_test_vectors.csv")
add_test(NAME kinematics COMMAND test_kinematics)
