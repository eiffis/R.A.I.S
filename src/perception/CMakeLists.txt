cmake_minimum_required(VERSION 3.8)
project(perception)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)

set(ONNXRUNTIME_DIR "$ENV{HOME}/onnxruntime" CACHE PATH "Extracted ONNX Runtime release")
if(NOT EXISTS "${ONNXRUNTIME_DIR}/include/onnxruntime_cxx_api.h")
  message(FATAL_ERROR "ONNX Runtime not found in ${ONNXRUNTIME_DIR} (see README.md)")
endif()

add_executable(perception_node src/perception.cpp)
ament_target_dependencies(perception_node rclcpp sensor_msgs vision_msgs)
target_compile_features(perception_node PRIVATE cxx_std_17)
target_include_directories(perception_node PRIVATE include ${OpenCV_INCLUDE_DIRS})
target_include_directories(perception_node SYSTEM PRIVATE ${ONNXRUNTIME_DIR}/include)
target_link_libraries(perception_node ${OpenCV_LIBS} ${ONNXRUNTIME_DIR}/lib/libonnxruntime.so)
set_target_properties(perception_node PROPERTIES INSTALL_RPATH "${ONNXRUNTIME_DIR}/lib")

install(TARGETS perception_node
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_nms test/test_nms.cpp)
  target_compile_features(test_nms PRIVATE cxx_std_17)
  target_include_directories(test_nms PRIVATE include ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(test_nms ${OpenCV_LIBS})
endif()

ament_package()
