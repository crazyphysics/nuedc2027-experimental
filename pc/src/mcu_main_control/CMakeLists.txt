cmake_minimum_required(VERSION 3.8)
project(mcu_main_control)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(mcu_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# 引入共享控制模块 (locator/path_tracker/path_loader/actuator/interact)
# 该选项在 MCU 构建中默认关闭, 仅在 pc 侧打开
set(NUEDC_BUILD_CONTROL ON CACHE BOOL "构建上位机平面控制模块" FORCE)
add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../../../shared"
                 "${CMAKE_CURRENT_BINARY_DIR}/shared")

add_executable(mcu_main_control_node
  src/main.cpp
  src/main_control_node.cpp)

target_include_directories(mcu_main_control_node PRIVATE include)

target_link_libraries(mcu_main_control_node
  rclcpp::rclcpp
  ${mcu_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  tf2_ros::tf2_ros
  nuedc_control)

install(TARGETS mcu_main_control_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_package()
