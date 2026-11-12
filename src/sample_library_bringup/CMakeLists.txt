cmake_minimum_required(VERSION 3.8)
project(sample_library_bringup)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch maps
  DESTINATION share/${PROJECT_NAME}
)

ament_package()