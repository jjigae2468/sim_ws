cmake_minimum_required(VERSION 3.8)
project(f1tenth_navigation)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)

# 👇 [핵심] 파일 위치가 src/ 안에 있으므로 경로를 맞춰줍니다.
install(PROGRAMS
  src/twist_to_drive.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()