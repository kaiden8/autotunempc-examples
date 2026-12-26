cmake_minimum_required(VERSION 3.10)
project(lidar_obstacle_tracker_cpp)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(lidar_obstacle_tracker_node src/lidar_obstacle_tracker_node.cpp)
target_compile_options(lidar_obstacle_tracker_node PRIVATE -O3 -Wall -Wextra)
ament_target_dependencies(lidar_obstacle_tracker_node
  rclcpp
  sensor_msgs
  geometry_msgs
  tf2_ros
)

install(TARGETS lidar_obstacle_tracker_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
