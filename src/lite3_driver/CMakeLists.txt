cmake_minimum_required(VERSION 3.5)
project(lite3_driver)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)

include_directories(include)

add_library(${PROJECT_NAME}_utils STATIC utils/limits.cpp utils/cmd_vel_gate.cpp)
ament_target_dependencies(${PROJECT_NAME}_utils rclcpp geometry_msgs)

add_executable(cmd_vel_gate src/cmd_vel_gate.cpp)
target_link_libraries(cmd_vel_gate ${PROJECT_NAME}_utils)

install(TARGETS cmd_vel_gate DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
