cmake_minimum_required(VERSION 3.10)
project(metroml_static_cloud_tf)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)

add_library(cloud_frame_transformer SHARED
  src/cloud_frame_transformer.cpp
)
target_include_directories(cloud_frame_transformer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(cloud_frame_transformer
  rclcpp
  rclcpp_components
  sensor_msgs
  tf2
  tf2_ros
  tf2_eigen
  std_srvs
  geometry_msgs
  rcl_interfaces)
target_link_libraries(cloud_frame_transformer Eigen3::Eigen)

rclcpp_components_register_nodes(cloud_frame_transformer "metroml_static_cloud_tf::CloudFrameTransformer")

add_executable(cloud_frame_transformer_node src/main.cpp)
target_link_libraries(cloud_frame_transformer_node cloud_frame_transformer)
ament_target_dependencies(cloud_frame_transformer_node rclcpp)

install(TARGETS cloud_frame_transformer cloud_frame_transformer_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

ament_package()

