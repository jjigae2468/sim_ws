cmake_minimum_required(VERSION 3.8)
project(hybrid_controller_cpp)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 의존성 패키지 찾기
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED) # 추가됨: 시각화 메시지
find_package(Eigen3 REQUIRED)

# 헤더 파일 경로 포함 (이게 없어서 hpp 파일을 못 찾았습니다!)
include_directories(include)
include_directories(${EIGEN3_INCLUDE_DIRS})

# 실행 파일 생성
add_executable(hybrid_controller_node
  src/hybrid_controller_node.cpp
  src/mpc_steering_controller.cpp
  src/pid_speed_controller.cpp
)

# 의존성 링크
ament_target_dependencies(hybrid_controller_node
  rclcpp
  ackermann_msgs
  nav_msgs
  geometry_msgs
  sensor_msgs
  visualization_msgs # 추가됨
)

# Eigen 라이브러리 링크
target_link_libraries(hybrid_controller_node
  ${Eigen3_LIBRARIES}
)

# 설치 규칙
install(TARGETS
  hybrid_controller_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
