cmake_minimum_required(VERSION 3.16)
project(nmpc_driving_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  msg/ReferencePoint.msg
  msg/Reference.msg
  msg/Circle.msg
  msg/ObstaclePrediction.msg
  msg/ObstaclePredictions.msg
  DEPENDENCIES std_msgs)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
