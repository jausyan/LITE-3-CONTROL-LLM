cmake_minimum_required(VERSION 3.0.2)
project(lite3_nav)

add_compile_options(-std=c++14 -Wall -Wextra)
find_package(catkin REQUIRED COMPONENTS roscpp actionlib move_base_msgs geometry_msgs nav_msgs)
find_package(yaml-cpp REQUIRED)
catkin_package()
include_directories(include ${catkin_INCLUDE_DIRS})

add_library(${PROJECT_NAME}_utils STATIC
  utils/places.cpp utils/cli.cpp utils/pose.cpp utils/nav_client.cpp)
target_link_libraries(${PROJECT_NAME}_utils ${catkin_LIBRARIES} yaml-cpp)

foreach(exe save_place go_to_place set_initial_pose navigate_route)
  add_executable(${exe} src/${exe}.cpp)
  target_link_libraries(${exe} ${PROJECT_NAME}_utils)
endforeach()

install(TARGETS save_place go_to_place set_initial_pose navigate_route
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
