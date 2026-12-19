cmake_minimum_required(VERSION 3.16)
project(actuator LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(actuator STATIC
    src/speed_planner.cpp
    src/actuator.cpp)
target_include_directories(actuator PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_features(actuator PUBLIC cxx_std_17)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(actuator PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

# 测试是可选项：本工程单独构建时默认开启；作为子目录被其他工程引入时默认关闭
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    set(_actuator_tests_default ON)
else()
    set(_actuator_tests_default OFF)
endif()

option(ACTUATOR_BUILD_TESTS
       "Build host-side GoogleTest targets" ${_actuator_tests_default})

if(ACTUATOR_BUILD_TESTS)
    enable_testing()
    add_subdirectory(test)
endif()
