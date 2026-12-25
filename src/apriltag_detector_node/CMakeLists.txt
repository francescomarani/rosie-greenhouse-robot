cmake_minimum_required(VERSION 3.8)
project(apriltag_detector_node)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(apriltag REQUIRED)

add_executable(apriltag_detector_node src/apriltag_detector_node.cpp)
target_include_directories(apriltag_detector_node PRIVATE /usr/include ${apriltag_INCLUDE_DIRS})
target_link_libraries(apriltag_detector_node apriltag::apriltag)
target_compile_features(apriltag_detector_node PUBLIC c_std_99 cxx_std_17)
ament_target_dependencies(apriltag_detector_node rclcpp sensor_msgs std_msgs cv_bridge OpenCV apriltag)

install(TARGETS apriltag_detector_node DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/greenhouse_bridge.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_package()
