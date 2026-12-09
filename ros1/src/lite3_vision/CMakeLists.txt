cmake_minimum_required(VERSION 3.0.2)
project(lite3_vision)

add_compile_options(-std=c++14 -Wall -Wextra)
find_package(catkin REQUIRED COMPONENTS roscpp sensor_msgs geometry_msgs std_msgs lite3_msgs)
find_package(OpenCV REQUIRED COMPONENTS core imgproc dnn calib3d videoio)
catkin_package()

find_library(ORT_LIB onnxruntime HINTS /usr/local/lib)
find_path(ORT_INC onnxruntime_cxx_api.h HINTS /usr/local/include /usr/local/include/onnxruntime)

include_directories(include ${catkin_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})

add_library(${PROJECT_NAME}_utils STATIC
  utils/backend.cpp utils/detector.cpp utils/pose.cpp utils/confirm.cpp utils/draw.cpp
  utils/image_convert.cpp utils/vision_node.cpp utils/image_source_node.cpp)
target_link_libraries(${PROJECT_NAME}_utils ${catkin_LIBRARIES} ${OpenCV_LIBRARIES})
add_dependencies(${PROJECT_NAME}_utils ${catkin_EXPORTED_TARGETS})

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

install(TARGETS vision_lite3 image_source RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(test_vision test/test_vision.cpp)
  target_link_libraries(test_vision ${PROJECT_NAME}_utils)
endif()
