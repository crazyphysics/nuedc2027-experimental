# ---------------------------------------------------------------------------
# MSPM0 目标编译 / 链接配置（类似 STM32CubeMX 的 cmake 目标配置文件）
#
# 用法（在 CMakeLists.txt 中）：
#   include(cmake/mspm0_compiler.cmake)
#   mspm0_configure_target(${PROJECT_NAME})
#
# 依赖以下变量（在 CMakeLists.txt 中定义）：
#   MSPM0_SDK_ROOT   MSPM0 SDK 根目录
#   MSPM0_CORE_DIR   Core/ 目录（device_linker.cmd、device.cmd.genlibs 所在）
#   MSPM0_CORE_INC   Core/inc（生成的 .h）
#   DEVICE_DEFINE    器件宏，如 __MSPM0G3507__
#
# 该文件只负责“怎么编译/链接”，不负责生成任何文件。
# ---------------------------------------------------------------------------

function(mspm0_configure_target target)
    # ---- 头文件搜索路径 ----
    target_include_directories(${target} PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}
        ${MSPM0_CORE_INC}
        ${MSPM0_SDK_ROOT}/source
        ${MSPM0_SDK_ROOT}/source/third_party/CMSIS/Core/Include)

    # ---- 编译宏 ----
    target_compile_definitions(${target} PRIVATE
        ${DEVICE_DEFINE}
        __USE_SYSCONFIG__)

    # ---- 链接器搜索路径 / 选项 ----
    target_link_options(${target} PRIVATE
        -Wl,-i${MSPM0_SDK_ROOT}/source
        -Wl,-i${CMAKE_CURRENT_SOURCE_DIR}
        -Wl,-i${MSPM0_CORE_DIR}
        -Wl,-i${TIARMCLANG_LIB_DIR}
        -Wl,--rom_model
        -Wl,--warn_sections
        -Wl,--diag_wrap=off
        -Wl,--display_error_number
        -Wl,-m${CMAKE_CURRENT_BINARY_DIR}/${target}.map
        -Wl,--xml_link_info=${CMAKE_CURRENT_BINARY_DIR}/${target}_linkInfo.xml)

    # ---- 链接输入（顺序与 CCS ORDERED_OBJS 一致：objects 之后）----
    target_link_libraries(${target} PRIVATE
        "-Wl,-l${MSPM0_CORE_DIR}/device_linker.cmd"
        "-Wl,-l${MSPM0_CORE_DIR}/device.cmd.genlibs"
        "-Wl,-llibc.a")

    # ---- 产物：ELF，输出到 build/ ----
    set_target_properties(${target} PROPERTIES
        OUTPUT_NAME  ${target}
        SUFFIX       ".elf"
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}"
        LINK_DEPENDS "${MSPM0_CORE_DIR}/device_linker.cmd;${MSPM0_CORE_DIR}/device.cmd.genlibs")
endfunction()
