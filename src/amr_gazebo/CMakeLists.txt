cmake_minimum_required(VERSION 3.10)
project(amr_gazebo NONE)

find_package(ament_cmake REQUIRED)

# Data files -> install/amr_gazebo/share/amr_gazebo/
install(DIRECTORY worlds urdf meshes launch config rviz
  DESTINATION share/${PROJECT_NAME})

# Python helper nodes -> install/amr_gazebo/lib/amr_gazebo/ (runnable with ros2 run)
install(PROGRAMS scripts/tof_scan_to_range.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
