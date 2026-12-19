# 宿主机测试：只依赖 interact 与 GoogleTest
find_package(GTest REQUIRED)
include(GoogleTest)

foreach(test_name
    test_interact
)
    add_executable(${test_name} ${test_name}.cpp)
    target_link_libraries(${test_name} PRIVATE interact GTest::gtest_main)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${test_name} PRIVATE -Wall -Wextra -Wpedantic -Werror)
    endif()
    gtest_discover_tests(${test_name})
endforeach()
