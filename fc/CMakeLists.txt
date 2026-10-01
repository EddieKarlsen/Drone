cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(drone_fc)

target_include_directories(app PRIVATE include)

target_sources(app PRIVATE
  src/main.cpp
  src/mixer.cpp
)

target_sources_ifdef(CONFIG_DRONE_SIM_IMU app PRIVATE drivers/sim_imu.c)
target_sources_ifdef(CONFIG_DRONE_SIM_PWM app PRIVATE drivers/sim_pwm.c)
