cmake_minimum_required(VERSION 3.10)
project(metroml_tf_control)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(yaml-cpp REQUIRED)

add_executable(tf_control_node src/tf_control_node.cpp)
ament_target_dependencies(tf_control_node rclcpp tf2_ros geometry_msgs std_srvs)
# Require C++17 for <filesystem>
target_compile_features(tf_control_node PRIVATE cxx_std_17)
target_link_libraries(tf_control_node yaml-cpp)

install(TARGETS tf_control_node
  RUNTIME DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

ament_package()

