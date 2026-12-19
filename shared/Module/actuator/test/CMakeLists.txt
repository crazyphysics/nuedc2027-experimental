# 宿主机测试：只依赖 actuator 与 GoogleTest
find_package(GTest REQUIRED)
include(GoogleTest)

foreach(test_name
    test_speed_planner
    test_actuator
)
    add_executable(${test_name} ${test_name}.cpp)
    target_link_libraries(${test_name} PRIVATE actuator GTest::gtest_main)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${test_name} PRIVATE -Wall -Wextra -Wpedantic -Werror)
    endif()
    gtest_discover_tests(${test_name})
endforeach()
