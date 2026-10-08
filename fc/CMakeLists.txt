cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(drone_fc)

include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/strict_warnings.cmake)
drone_strict_warnings(app)

target_include_directories(app PRIVATE include)

target_sources(app PRIVATE
  src/altitude.cpp
  src/commander.cpp
  src/estimator.cpp
  src/flight_control.cpp
  src/main.cpp
  src/mixer.cpp
  src/pid.cpp
)

target_sources_ifdef(CONFIG_DRONE_SIM_IMU app PRIVATE drivers/sim_imu.c)
target_sources_ifdef(CONFIG_DRONE_SIM_BARO app PRIVATE drivers/sim_baro.c)
target_sources_ifdef(CONFIG_DRONE_SIM_PWM app PRIVATE drivers/sim_pwm.c)
