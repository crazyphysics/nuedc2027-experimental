cmake_minimum_required(VERSION 3.8)
project(mcu_serial_bridge)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(mcu_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# 跨平台共享协议头文件目录 (header-only, 无需链接)
get_filename_component(NUEDC_SHARED_DIR
  "${CMAKE_CURRENT_SOURCE_DIR}/../../../shared" ABSOLUTE)

add_executable(mcu_serial_bridge_node
  src/main.cpp
  src/bridge_node.cpp
  src/serial_port.cpp)

target_include_directories(mcu_serial_bridge_node PRIVATE
  include
  "${NUEDC_SHARED_DIR}/Protocol")

target_link_libraries(mcu_serial_bridge_node
  rclcpp::rclcpp
  ${mcu_msgs_TARGETS}
  ${geometry_msgs_TARGETS})

install(TARGETS mcu_serial_bridge_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_package()
