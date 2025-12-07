cmake_minimum_required(VERSION 3.8)
project(f110_msgs)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# 1. 빌드 도구 찾기
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

# ⚠ 중요: 여기에 find_package(f110_msgs REQUIRED)가 있으면 안 됩니다! (삭제하세요)

# 2. 인터페이스(메시지) 생성
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Obstacle.msg"
  "msg/ObstacleArray.msg"
  DEPENDENCIES std_msgs
)

# 3. 패키지 내보내기
ament_export_dependencies(rosidl_default_runtime)
ament_package()
