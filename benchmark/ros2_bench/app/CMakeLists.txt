cmake_minimum_required(VERSION 3.16)
project(ros2_bench_app)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ros2_bench_msgs REQUIRED)

add_executable(ros2_bench src/main.cpp src/mem_bench.cpp)
target_include_directories(ros2_bench PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../../src")
target_compile_options(ros2_bench PRIVATE -O3 -DNDEBUG -Wall -Wextra)
ament_target_dependencies(ros2_bench rclcpp ros2_bench_msgs)
target_link_libraries(ros2_bench rt pthread)

install(TARGETS ros2_bench DESTINATION lib/${PROJECT_NAME})
ament_package()
