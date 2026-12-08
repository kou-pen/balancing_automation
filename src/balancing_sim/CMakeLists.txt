cmake_minimum_required(VERSION 3.16)
project(balancing_sim)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY worlds config launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/pointcloud_valid_filter.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
