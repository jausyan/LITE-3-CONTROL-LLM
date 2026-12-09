cmake_minimum_required(VERSION 3.5)
project(lite3_vision)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc dnn calib3d videoio)
find_package(lite3_msgs REQUIRED)

find_library(ORT_LIB onnxruntime HINTS /usr/local/lib)
find_path(ORT_INC onnxruntime_cxx_api.h HINTS /usr/local/include /usr/local/include/onnxruntime)

include_directories(include)

add_library(${PROJECT_NAME}_utils STATIC
  utils/backend.cpp utils/detector.cpp utils/pose.cpp utils/confirm.cpp utils/draw.cpp
  utils/vision_node.cpp utils/image_source_node.cpp)
ament_target_dependencies(${PROJECT_NAME}_utils
  rclcpp sensor_msgs geometry_msgs std_msgs cv_bridge OpenCV lite3_msgs)

if(ORT_LIB AND ORT_INC)
  message(STATUS "ONNX Runtime: ${ORT_LIB}")
  target_compile_definitions(${PROJECT_NAME}_utils PUBLIC LITE3_ORT=1)
  target_include_directories(${PROJECT_NAME}_utils PUBLIC ${ORT_INC})
  target_link_libraries(${PROJECT_NAME}_utils ${ORT_LIB})
else()
  message(WARNING "ONNX Runtime not found: only backend:=opencv is available")
endif()

foreach(exe vision_lite3 image_source)
  add_executable(${exe} src/${exe}.cpp)
  target_link_libraries(${exe} ${PROJECT_NAME}_utils)
endforeach()

install(TARGETS vision_lite3 image_source DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_vision test/test_vision.cpp)
  target_link_libraries(test_vision ${PROJECT_NAME}_utils)
endif()

ament_package()
