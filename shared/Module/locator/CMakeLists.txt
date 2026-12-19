cmake_minimum_required(VERSION 3.16)
project(locator LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

# kalman/ 是不改动的 vendored 纯头文件库，只依赖 Eigen
find_package(Eigen3 3.3 REQUIRED NO_MODULE)

add_library(locator STATIC
    src/locator.cpp
    src/motion_model.cpp
    src/calibrator.cpp)

target_include_directories(locator PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/kalman)

target_compile_features(locator PUBLIC cxx_std_17)
target_link_libraries(locator PUBLIC Eigen3::Eigen)

# 与目标工程保持一致的严格编译选项：无异常、无 RTTI、告警即错误
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(locator PRIVATE -Wall -Wextra -Werror -fno-exceptions -fno-rtti)
endif()

option(LOCATOR_BUILD_TESTS "Build host-side GoogleTest targets" ON)

if(LOCATOR_BUILD_TESTS)
    enable_testing()
    find_package(GTest REQUIRED)
    include(GoogleTest)

    foreach(test_name
        test_motion_model     # 运动模型与雅可比
        test_ekf              # 端到端定位场景
        test_calibrator       # 静止零偏/方差标定
        test_no_alloc         # 无堆分配验证
    )
        add_executable(${test_name} test/${test_name}.cpp)
        target_link_libraries(${test_name} PRIVATE locator GTest::gtest_main)
        # 测试代码不把告警当错误，避免上游 GoogleTest 头文件告警导致构建失败
        if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
            target_compile_options(${test_name} PRIVATE -Wall -Wextra -fno-exceptions -fno-rtti)
        endif()
        gtest_discover_tests(${test_name})
    endforeach()
endif()
