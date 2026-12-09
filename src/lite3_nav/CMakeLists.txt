cmake_minimum_required(VERSION 3.5)
project(lite3_nav)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(yaml_cpp_vendor QUIET)
find_package(yaml-cpp REQUIRED)

include_directories(include)

add_library(${PROJECT_NAME}_utils STATIC
  utils/places.cpp utils/cli.cpp utils/pose.cpp utils/nav_client.cpp)
ament_target_dependencies(${PROJECT_NAME}_utils
  rclcpp rclcpp_action geometry_msgs nav2_msgs tf2_ros)
target_link_libraries(${PROJECT_NAME}_utils yaml-cpp)

foreach(exe save_place go_to_place set_initial_pose)
  add_executable(${exe} src/${exe}.cpp)
  target_link_libraries(${exe} ${PROJECT_NAME}_utils)
endforeach()

install(TARGETS save_place go_to_place set_initial_pose DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config params DESTINATION share/${PROJECT_NAME})

ament_package()
