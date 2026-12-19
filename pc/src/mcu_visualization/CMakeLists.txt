cmake_minimum_required(VERSION 3.8)
project(mcu_visualization)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(mcu_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

add_executable(mcu_viz_node
  src/main.cpp
  src/mcu_viz_node.cpp)

target_include_directories(mcu_viz_node PRIVATE include)

target_link_libraries(mcu_viz_node
  rclcpp::rclcpp
  ${mcu_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${visualization_msgs_TARGETS})

install(TARGETS mcu_viz_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY urdf config launch rviz DESTINATION share/${PROJECT_NAME})

ament_package()
