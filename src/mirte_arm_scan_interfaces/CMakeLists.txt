cmake_minimum_required(VERSION 3.8)
project(mirte_arm_scan_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME} "action/MoveArmView.action")

ament_package()
