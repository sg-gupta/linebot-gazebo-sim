cmake_minimum_required(VERSION 3.8)
project(linebot_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(line_follower src/line_follower.cpp)
ament_target_dependencies(line_follower rclcpp sensor_msgs geometry_msgs)

install(PROGRAMS 
  bump.py 
  tune.py
  DESTINATION lib/${PROJECT_NAME})

install(TARGETS 
  line_follower 
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY 
  urdf 
  worlds 
  launch 
  DESTINATION share/${PROJECT_NAME})

ament_package()
