cmake_minimum_required(VERSION 3.0.2)
project(lite3_sequence)

add_compile_options(-std=c++14 -Wall -Wextra)
find_package(catkin REQUIRED COMPONENTS roscpp nav_msgs geometry_msgs std_msgs tf message_transformer)
catkin_package()
include_directories(include ${catkin_INCLUDE_DIRS})

add_library(${PROJECT_NAME}_utils STATIC utils/math_.cpp utils/control_.cpp)
target_link_libraries(${PROJECT_NAME}_utils ${catkin_LIBRARIES})
add_dependencies(${PROJECT_NAME}_utils ${catkin_EXPORTED_TARGETS})

add_executable(forward_test src/forward_test.cpp)
target_link_libraries(forward_test ${PROJECT_NAME}_utils)

install(TARGETS forward_test RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(test_control test/test_control.cpp)
  target_link_libraries(test_control ${PROJECT_NAME}_utils)
endif()
