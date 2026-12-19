cmake_minimum_required(VERSION 3.22)

# 跨平台共享包：算法工具与通信协议，不依赖具体硬件平台或工具链
project(nuedc_shared LANGUAGES CXX)

add_library(nuedc_shared STATIC
  Algorithm/alg_regular.cpp
)

target_include_directories(nuedc_shared PUBLIC
  "${CMAKE_CURRENT_SOURCE_DIR}/Algorithm"
  "${CMAKE_CURRENT_SOURCE_DIR}/Protocol"
)

target_compile_features(nuedc_shared PUBLIC cxx_std_17)

# 上位机平面定位/跟踪/执行器模块（依赖 Eigen3，仅 PC 侧构建时开启，MCU 工程默认关闭）
option(NUEDC_BUILD_CONTROL "构建上位机平面控制模块 (需要 Eigen3)" OFF)

if(NUEDC_BUILD_CONTROL)
  find_package(Eigen3 REQUIRED NO_MODULE)

  add_library(nuedc_control STATIC
    Module/locator/src/locator.cpp
    Module/locator/src/motion_model.cpp
    Module/locator/src/calibrator.cpp
    Module/path_tracker/src/segment_geometry.cpp
    Module/path_tracker/src/path_cursor.cpp
    Module/path_tracker/src/tracker.cpp
    Module/path_loader/src/loader.cpp
    Module/actuator/src/speed_planner.cpp
    Module/actuator/src/actuator.cpp
    Module/interact/src/interact.cpp
  )

  target_include_directories(nuedc_control PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/Module"
    "${CMAKE_CURRENT_SOURCE_DIR}/Module/common"
    "${CMAKE_CURRENT_SOURCE_DIR}/Module/locator/include"
    "${CMAKE_CURRENT_SOURCE_DIR}/Module/path_tracker/include"
    "${CMAKE_CURRENT_SOURCE_DIR}/Module/path_loader/include"
    "${CMAKE_CURRENT_SOURCE_DIR}/Module/actuator/include"
    "${CMAKE_CURRENT_SOURCE_DIR}/Module/interact/include"
    "${CMAKE_CURRENT_SOURCE_DIR}/Algorithm/kalman"
  )

  target_link_libraries(nuedc_control PUBLIC Eigen3::Eigen)
  target_compile_features(nuedc_control PUBLIC cxx_std_17)
endif()
