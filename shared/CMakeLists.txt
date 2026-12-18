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
