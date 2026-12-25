cmake_minimum_required(VERSION 3.8)
project(greenhouse_exploration)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(greenhouse_box_detector REQUIRED)
find_package(mirte_arm_scan_interfaces REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/ExploreUntilBoxes.action"
  "action/InspectBox.action"
  "action/PatrolBoxes.action"
  DEPENDENCIES
    geometry_msgs
    greenhouse_box_detector
)

rosidl_get_typesupport_target(
  cpp_typesupport_target
  ${PROJECT_NAME}
  "rosidl_typesupport_cpp"
)

add_executable(exploration_node
  src/exploration_node.cpp
  src/exploration_node_main.cpp
  src/frontier_detector.cpp
  src/geometry_utils.cpp
)

target_include_directories(exploration_node
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp>
    $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(exploration_node
  geometry_msgs
  greenhouse_box_detector
  nav2_msgs
  nav_msgs
  rclcpp
  rclcpp_action
  std_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
  visualization_msgs
)

target_link_libraries(exploration_node
  "${cpp_typesupport_target}"
)

add_dependencies(exploration_node
  ${PROJECT_NAME}__rosidl_generator_cpp
)

add_executable(inspect_node
  src/inspect_node.cpp
  src/geometry_utils.cpp
)

target_include_directories(inspect_node
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp>
    $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(inspect_node
  geometry_msgs
  greenhouse_box_detector
  mirte_arm_scan_interfaces
  nav2_msgs
  rclcpp
  rclcpp_action
  std_msgs
  tf2
  tf2_geometry_msgs
)

target_link_libraries(inspect_node
  "${cpp_typesupport_target}"
)

add_dependencies(inspect_node
  ${PROJECT_NAME}__rosidl_generator_cpp
)

add_executable(patrol_node
  src/patrol_node.cpp
)

target_include_directories(patrol_node
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp>
    $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(patrol_node
  geometry_msgs
  greenhouse_box_detector
  rclcpp
  rclcpp_action
  std_msgs
)

target_link_libraries(patrol_node
  "${cpp_typesupport_target}"
)

add_dependencies(patrol_node
  ${PROJECT_NAME}__rosidl_generator_cpp
)

install(TARGETS
  exploration_node
  inspect_node
  patrol_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_frontier_detector
    test/test_frontier_detector.cpp src/frontier_detector.cpp)
  target_include_directories(test_frontier_detector PRIVATE include)
  ament_target_dependencies(test_frontier_detector rclcpp nav_msgs geometry_msgs)
  target_link_libraries(test_frontier_detector "${cpp_typesupport_target}")
endif()

ament_package()
