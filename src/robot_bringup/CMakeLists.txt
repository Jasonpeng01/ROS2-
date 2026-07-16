cmake_minimum_required(VERSION 3.8)
project(robot_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config rviz maps
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/set_init_pose.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
