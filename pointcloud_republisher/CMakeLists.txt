cmake_minimum_required(VERSION 3.8)
project(pointcloud_republisher)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rmw REQUIRED)

add_executable(pointcloud_republisher_node
  src/main.cpp
  src/pointcloud_republisher_node.cpp
)

target_compile_features(pointcloud_republisher_node PUBLIC cxx_std_17)

ament_target_dependencies(pointcloud_republisher_node
  rclcpp
  rosbag2_cpp
  rosbag2_storage
  sensor_msgs
  rmw
)

install(TARGETS pointcloud_republisher_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../config
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()