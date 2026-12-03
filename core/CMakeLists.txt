cmake_minimum_required(VERSION 3.16)
project(fsw_core VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(FSW_BUILD_PYTHON "Build pybind11 Python bindings (_fsw_core)" ON)
option(FSW_BUILD_TESTS "Build C++ unit tests" ON)

add_library(fsw_core STATIC
  src/single_track_mf.cpp
  src/race_control.cpp
  src/auto_follow.cpp
  src/sensors.cpp
  src/orchestrator.cpp
)

set_target_properties(fsw_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

target_include_directories(fsw_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_compile_options(fsw_core PRIVATE -Wall -Wextra -Wpedantic)

if(FSW_BUILD_PYTHON)
  find_package(pybind11 REQUIRED)
  pybind11_add_module(_fsw_core src/bindings.cpp)
  target_link_libraries(_fsw_core PRIVATE fsw_core)
endif()

if(FSW_BUILD_TESTS)
  enable_testing()
  add_executable(test_fsw_core tests/test_core.cpp)
  target_link_libraries(test_fsw_core PRIVATE fsw_core)
  add_test(NAME test_fsw_core COMMAND test_fsw_core)
endif()
