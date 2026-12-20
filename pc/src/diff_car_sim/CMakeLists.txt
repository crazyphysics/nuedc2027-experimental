cmake_minimum_required(VERSION 3.8)
project(diff_car_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(mcu_msgs REQUIRED)
find_package(gazebo_dev REQUIRED)
find_package(gazebo_ros REQUIRED)

# ---- Gazebo Classic 模型插件: /cmd_vel -> 差速车轮 ----
add_library(diff_car_sim_cmd_vel_drive SHARED
  src/cmd_vel_drive.cpp
)

ament_target_dependencies(diff_car_sim_cmd_vel_drive
  rclcpp
  geometry_msgs
  gazebo_ros
)

target_include_directories(diff_car_sim_cmd_vel_drive SYSTEM PRIVATE ${gazebo_dev_INCLUDE_DIRS})
target_link_directories(diff_car_sim_cmd_vel_drive PRIVATE ${gazebo_dev_LIBRARY_DIRS})
target_link_libraries(diff_car_sim_cmd_vel_drive ${gazebo_dev_LIBRARIES})
target_compile_features(diff_car_sim_cmd_vel_drive PRIVATE cxx_std_17)

# ---- Gazebo Classic 模型插件: IMU + 轮速 (带 bias/噪声) -> /mcu_state ----
add_library(diff_car_sim_sensors SHARED
  src/sensor_publisher.cpp
)

ament_target_dependencies(diff_car_sim_sensors
  rclcpp
  gazebo_ros
  mcu_msgs
)

target_include_directories(diff_car_sim_sensors SYSTEM PRIVATE ${gazebo_dev_INCLUDE_DIRS})
target_link_directories(diff_car_sim_sensors PRIVATE ${gazebo_dev_LIBRARY_DIRS})
target_link_libraries(diff_car_sim_sensors ${gazebo_dev_LIBRARIES})
target_compile_features(diff_car_sim_sensors PRIVATE cxx_std_17)

install(TARGETS
    diff_car_sim_cmd_vel_drive
    diff_car_sim_sensors
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY launch world config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
