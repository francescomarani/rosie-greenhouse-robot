cmake_minimum_required(VERSION 3.8)
project(greenhouse_box_detector)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/GreenhouseBoxDetection.msg"
  "msg/GreenhouseBoxDetectionArray.msg"
  DEPENDENCIES
    std_msgs
    geometry_msgs
)

add_executable(greenhouse_box_detector_node
  src/greenhouse_box_detector_node.cpp
)

add_executable(greenhouse_box_tracker_node
  src/box_tracker.cpp
  src/box_tracker_node.cpp
)

target_include_directories(greenhouse_box_detector_node
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_include_directories(greenhouse_box_tracker_node
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(greenhouse_box_detector_node
  rclcpp
  nav_msgs
  geometry_msgs
)

ament_target_dependencies(greenhouse_box_tracker_node
  rclcpp
  geometry_msgs
  tf2
  tf2_geometry_msgs
)

target_link_libraries(greenhouse_box_detector_node
  ${OpenCV_LIBRARIES}
)

rosidl_get_typesupport_target(
  cpp_typesupport_target
  ${PROJECT_NAME}
  "rosidl_typesupport_cpp"
)

target_link_libraries(greenhouse_box_detector_node
  "${cpp_typesupport_target}"
)

target_link_libraries(greenhouse_box_tracker_node
  "${cpp_typesupport_target}"
)

install(TARGETS
  greenhouse_box_detector_node
  greenhouse_box_tracker_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_box_detector test/test_box_detector.cpp src/box_tracker.cpp)
  target_include_directories(test_box_detector PRIVATE include)
  ament_target_dependencies(test_box_detector rclcpp geometry_msgs tf2 tf2_geometry_msgs)
  target_link_libraries(test_box_detector "${cpp_typesupport_target}")
endif()

ament_package()
