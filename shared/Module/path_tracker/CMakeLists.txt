cmake_minimum_required(VERSION 3.16)
project(path_tracker LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(ENABLE_SANITIZERS "Build with AddressSanitizer and UndefinedBehaviorSanitizer" OFF)

add_library(path_tracker STATIC
    src/segment_geometry.cpp
    src/path_cursor.cpp
    src/tracker.cpp
)
target_include_directories(path_tracker PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/..
)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(path_tracker PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

if(ENABLE_SANITIZERS)
    target_compile_options(path_tracker PUBLIC -fsanitize=address,undefined -fno-omit-frame-pointer)
    target_link_options(path_tracker PUBLIC -fsanitize=address,undefined)
endif()

# 测试是可选项：本工程单独构建时默认开启；作为子目录被其他工程引入时默认关闭，
# 避免把 GoogleTest 变成库使用方的硬依赖。测试的 CMake 配置在 test/CMakeLists.txt。
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    set(_path_tracker_tests_default ON)
else()
    set(_path_tracker_tests_default OFF)
endif()

option(PATH_TRACKER_BUILD_TESTS
       "Build host-side GoogleTest targets" ${_path_tracker_tests_default})

if(PATH_TRACKER_BUILD_TESTS)
    enable_testing()
    add_subdirectory(test)
endif()
