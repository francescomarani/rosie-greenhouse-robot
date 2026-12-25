cmake_minimum_required(VERSION 3.8)
project(greenhouse_state_machine)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(greenhouse_box_detector REQUIRED)
find_package(greenhouse_exploration REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(fsm_node src/fsm_node.cpp)
ament_target_dependencies(fsm_node
  greenhouse_box_detector
  greenhouse_exploration
  rclcpp
  rclcpp_action
  std_msgs
)

install(TARGETS fsm_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_state_machine test/test_state_machine.py TIMEOUT 120)
endif()

ament_package()
