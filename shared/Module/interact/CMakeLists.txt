cmake_minimum_required(VERSION 3.16)
project(interact LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# 依赖的模块工程：若目标已存在则直接复用，否则把源码目录作为子目录加入。
# locator 提供两状态 KF（陀螺航向 + 零偏）；其单元测试在模块目录单独运行。
if(NOT TARGET locator)
    if(NOT DEFINED LOCATOR_BUILD_TESTS)
        set(LOCATOR_BUILD_TESTS OFF CACHE BOOL "Build host-side GoogleTest targets" FORCE)
    endif()
    add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../module/locator
                     ${CMAKE_CURRENT_BINARY_DIR}/module/locator)
endif()

if(NOT TARGET path_tracker)
    add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../module/path_tracker
                     ${CMAKE_CURRENT_BINARY_DIR}/module/path_tracker)
endif()

if(NOT TARGET actuator)
    add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../module/actuator
                     ${CMAKE_CURRENT_BINARY_DIR}/module/actuator)
endif()

add_library(interact STATIC src/interact.cpp)
target_include_directories(interact PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_features(interact PUBLIC cxx_std_17)
target_link_libraries(interact PUBLIC locator path_tracker actuator)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(interact PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

# 测试是可选项：本工程单独构建时默认开启；作为子目录被其他工程引入时默认关闭
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    set(_interact_tests_default ON)
else()
    set(_interact_tests_default OFF)
endif()

option(INTERACT_BUILD_TESTS
       "Build host-side GoogleTest targets" ${_interact_tests_default})

if(INTERACT_BUILD_TESTS)
    enable_testing()
    add_subdirectory(test)
endif()
