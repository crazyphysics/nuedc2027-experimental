# 宿主机测试：依赖 path_loader、GoogleTest；集成用例额外链接 path_tracker
find_package(GTest REQUIRED)
include(GoogleTest)

# 独立构建 path_loader 时，为集成测试临时把 path_tracker 作为子目录加入
# （path_tracker 的测试在被作为子目录引入时默认关闭）
if(NOT TARGET path_tracker)
    add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../path_tracker
                     ${CMAKE_CURRENT_BINARY_DIR}/path_tracker)
endif()

foreach(test_name
    test_loader           # 格式解析、校验、v1/v2、字节序
    test_loader_tracker   # Load -> Tracker::Start/Update 集成
)
    add_executable(${test_name} ${test_name}.cpp)
    target_link_libraries(${test_name} PRIVATE path_loader path_tracker GTest::gtest_main)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${test_name} PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    gtest_discover_tests(${test_name})
endforeach()

target_compile_definitions(test_loader PRIVATE
    PATH_LOADER_EXAMPLE_FILE="${CMAKE_CURRENT_SOURCE_DIR}/../example/heart.path")
