cmake_minimum_required(VERSION 3.8)
project(pointcloud_processer)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(tf2_ros REQUIRED)

# yaml-cpp ライブラリを探す
find_package(yaml-cpp REQUIRED)

add_executable(pointcloud_processer_node
  src/main.cpp
  src/preprocesser.cpp
)

target_compile_features(pointcloud_processer_node PUBLIC cxx_std_17)

ament_target_dependencies(pointcloud_processer_node
  rclcpp
  sensor_msgs
  pcl_conversions
  tf2_ros
)

target_link_libraries(pointcloud_processer_node
  yaml-cpp
)

install(TARGETS pointcloud_processer_node
  DESTINATION lib/${PROJECT_NAME}
)

# プロジェクトルートのconfig/ディレクトリをインストール
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../config
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
