cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(control_test)

include(${CMAKE_CURRENT_SOURCE_DIR}/../../cmake/strict_warnings.cmake)
drone_strict_warnings(app)

set(FC_SRC ${CMAKE_CURRENT_SOURCE_DIR}/../../src)
target_include_directories(app PRIVATE ${FC_SRC})
target_sources(app PRIVATE
  src/main.cpp
  ${FC_SRC}/altitude.cpp
  ${FC_SRC}/commander.cpp
  ${FC_SRC}/estimator.cpp
  ${FC_SRC}/flight_control.cpp
  ${FC_SRC}/mixer.cpp
  ${FC_SRC}/pid.cpp
)
