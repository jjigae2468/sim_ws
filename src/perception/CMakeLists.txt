cmake_minimum_required(VERSION 3.8)
project(perception)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(f110_msgs REQUIRED)

# Obstacle detector: LaserScan -> ObstacleArray
add_executable(obstacle_detector_node
  src/obstacle_detector.cpp
)
ament_target_dependencies(obstacle_detector_node
  rclcpp
  sensor_msgs
  f110_msgs
)

# Tracking node: ObstacleArray -> PointCloud2 for Nav2 costmap
add_executable(tracking_node
  src/tracking_node.cpp
)
ament_target_dependencies(tracking_node
  rclcpp
  sensor_msgs
  f110_msgs
)

# Install
install(TARGETS
  obstacle_detector_node
  tracking_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()