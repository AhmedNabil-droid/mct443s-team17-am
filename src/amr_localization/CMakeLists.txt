cmake_minimum_required(VERSION 3.8)
project(amr_localization)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/wheel_odom_node.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
