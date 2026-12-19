cmake_minimum_required(VERSION 3.16)
project(path_loader LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(path_loader STATIC src/loader.cpp)
target_include_directories(path_loader PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/..
)
target_compile_features(path_loader PUBLIC cxx_std_17)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(path_loader PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

# 测试是可选项：本工程单独构建时默认开启；作为子目录被其他工程引入时默认关闭
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    set(_path_loader_tests_default ON)
else()
    set(_path_loader_tests_default OFF)
endif()

option(PATH_LOADER_BUILD_TESTS
       "Build host-side GoogleTest targets" ${_path_loader_tests_default})

if(PATH_LOADER_BUILD_TESTS)
    enable_testing()
    add_subdirectory(test)
endif()
