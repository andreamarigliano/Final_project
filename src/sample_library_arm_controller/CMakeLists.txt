cmake_minimum_required(VERSION 3.8)
project(sample_library_arm_controller)

find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(realtime_tools REQUIRED)

add_library(${PROJECT_NAME} SHARED src/gravity_hold_controller.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)

ament_target_dependencies(${PROJECT_NAME}
  controller_interface
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  kdl_parser
  geometry_msgs
  std_msgs
  realtime_tools
)

target_include_directories(${PROJECT_NAME} PRIVATE ${orocos_kdl_INCLUDE_DIRS})
target_link_libraries(${PROJECT_NAME} ${orocos_kdl_LIBRARIES} Eigen3::Eigen)

pluginlib_export_plugin_description_file(
  controller_interface controller_plugins.xml
)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_export_libraries(${PROJECT_NAME})
ament_package()
