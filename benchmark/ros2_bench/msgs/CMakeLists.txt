cmake_minimum_required(VERSION 3.16)
project(ros2_bench_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Pod16.msg"
  "msg/Pod64.msg"
  "msg/Pod256.msg"
  "msg/Pod4k.msg"
  "msg/Pod64k.msg"
  "msg/Pod1m.msg"
  "msg/Pod4m.msg"
  "msg/Vec3.msg"
  "msg/SensorChunk.msg"
  "msg/NestedFrame.msg"
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
