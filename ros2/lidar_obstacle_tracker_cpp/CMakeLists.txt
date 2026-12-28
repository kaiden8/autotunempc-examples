cmake_minimum_required(VERSION 3.10)
project(lidar_obstacle_tracker_cpp)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(lidar_obstacle_tracker_core SHARED
  src/tracker_core.cpp
  src/tracker_c_api.cpp
)
target_include_directories(lidar_obstacle_tracker_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_compile_options(lidar_obstacle_tracker_core PRIVATE -O2 -Wall -Wextra -fPIC)
set_target_properties(lidar_obstacle_tracker_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(test_tracker_core test/test_tracker_core.cpp)
target_link_libraries(test_tracker_core PRIVATE lidar_obstacle_tracker_core)
target_compile_options(test_tracker_core PRIVATE -O2 -Wall -Wextra)

find_package(ament_cmake QUIET)
if(ament_cmake_FOUND)
  find_package(rclcpp REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(nav_msgs REQUIRED)
  find_package(builtin_interfaces REQUIRED)
  find_package(tf2 REQUIRED)
  find_package(tf2_ros REQUIRED)

  add_executable(lidar_obstacle_tracker_node src/lidar_obstacle_tracker_node.cpp)
  target_link_libraries(lidar_obstacle_tracker_node lidar_obstacle_tracker_core)
  target_compile_options(lidar_obstacle_tracker_node PRIVATE -O3 -Wall -Wextra)
  ament_target_dependencies(lidar_obstacle_tracker_node
    rclcpp builtin_interfaces sensor_msgs geometry_msgs nav_msgs tf2 tf2_ros)

  install(TARGETS lidar_obstacle_tracker_node lidar_obstacle_tracker_core
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION lib/${PROJECT_NAME}
  )
  install(DIRECTORY include/ DESTINATION include)
  ament_package()
endif()
