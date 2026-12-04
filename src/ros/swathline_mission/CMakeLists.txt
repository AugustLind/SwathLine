cmake_minimum_required(VERSION 3.8)
project(swathline_mission)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(margin_nav REQUIRED)
find_package(swathline_interfaces REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)

add_executable(
  swathline_mission_node
  src/main.cpp
  src/fsm.cpp
  src/avoidance.cpp
  src/states/state_disarm.cpp
  src/states/state_arming.cpp
  src/states/state_takeoff.cpp
  src/states/state_search.cpp
  src/states/state_return.cpp
  src/states/state_land.cpp)

target_include_directories(
  swathline_mission_node
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
         $<INSTALL_INTERFACE:include>)

ament_target_dependencies(
  swathline_mission_node
  rclcpp
  px4_msgs
  margin_nav
  swathline_interfaces
  rosgraph_msgs
  sensor_msgs
  std_msgs
  tf2)

install(TARGETS swathline_mission_node DESTINATION lib/${PROJECT_NAME})

ament_package()
