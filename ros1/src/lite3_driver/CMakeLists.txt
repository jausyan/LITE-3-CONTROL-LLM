cmake_minimum_required(VERSION 3.0.2)
project(lite3_driver)

add_compile_options(-std=c++14 -Wall -Wextra)
find_package(catkin REQUIRED COMPONENTS roscpp geometry_msgs)
catkin_package()
include_directories(include ${catkin_INCLUDE_DIRS})

add_library(${PROJECT_NAME}_utils STATIC utils/limits.cpp utils/cmd_vel_gate.cpp)
target_link_libraries(${PROJECT_NAME}_utils ${catkin_LIBRARIES})

add_executable(cmd_vel_gate src/cmd_vel_gate.cpp)
target_link_libraries(cmd_vel_gate ${PROJECT_NAME}_utils)

install(TARGETS cmd_vel_gate RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
