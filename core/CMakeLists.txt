cmake_minimum_required(VERSION 3.18)
project(fsdw_core VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(FSDW_BUILD_PYTHON "Build pybind11 Python bindings (_fsdw_core)" ON)
option(FSDW_BUILD_TESTS "Build C++ unit tests" ON)
option(FSDW_ENABLE_OCD "Enable TUMFTM Open-Car-Dynamics double-track backend" AUTO)

set(OCD_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../third_party/Open-Car-Dynamics")
set(USE_OCD OFF)
if(FSDW_ENABLE_OCD STREQUAL "ON")
  if(NOT EXISTS "${OCD_ROOT}/cmake_build/CMakeLists.txt")
    message(FATAL_ERROR "FSDW_ENABLE_OCD=ON but ${OCD_ROOT} not found. Run third_party/fetch_ocd.sh")
  endif()
  set(USE_OCD ON)
elseif(FSDW_ENABLE_OCD STREQUAL "AUTO" AND EXISTS "${OCD_ROOT}/cmake_build/CMakeLists.txt")
  set(USE_OCD ON)
endif()

set(FSDW_CORE_SOURCES
  src/single_track_mf.cpp
  src/race_control.cpp
  src/auto_follow.cpp
  src/sensors.cpp
  src/lidar.cpp
  src/orchestrator.cpp
)

if(USE_OCD)
  message(STATUS "FSDW Core: Enabling TUMFTM Open-Car-Dynamics backend from ${OCD_ROOT}")
  find_package(Eigen3 REQUIRED)
  add_subdirectory("${OCD_ROOT}/cmake_build" "${CMAKE_CURRENT_BINARY_DIR}/ocd_build" EXCLUDE_FROM_ALL)
  list(APPEND FSDW_CORE_SOURCES src/ocd_vehicle_model.cpp)
else()
  message(STATUS "FSDW Core: Building without Open-Car-Dynamics (using SingleTrackMFModel)")
endif()

add_library(fsdw_core STATIC ${FSDW_CORE_SOURCES})

set_target_properties(fsdw_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

target_include_directories(fsdw_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_compile_options(fsdw_core PRIVATE -Wall -Wextra -Wpedantic)

if(USE_OCD)
  target_compile_definitions(fsdw_core PUBLIC FSDW_ENABLE_OCD=1)
  target_link_libraries(fsdw_core PUBLIC lib_open_car_dynamics_cpp)
endif()

if(FSDW_BUILD_PYTHON)
  find_package(pybind11 REQUIRED)
  pybind11_add_module(_fsdw_core src/bindings.cpp)
  target_link_libraries(_fsdw_core PRIVATE fsdw_core)
  if(USE_OCD)
    set_target_properties(_fsdw_core PROPERTIES
      BUILD_RPATH "$ORIGIN/ocd_build"
      INSTALL_RPATH "$ORIGIN/ocd_build"
    )
  endif()
endif()

if(FSDW_BUILD_TESTS)
  enable_testing()
  add_executable(test_fsdw_core tests/test_core.cpp)
  target_link_libraries(test_fsdw_core PRIVATE fsdw_core)
  add_test(NAME test_fsdw_core COMMAND test_fsdw_core)
endif()
