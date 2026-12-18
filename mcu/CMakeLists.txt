cmake_minimum_required(VERSION 3.22)

# 生成 build/compile_commands.json 给 clangd 用
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

project(my_board C CXX)

# 跨平台共享包（算法 / 协议），源码位于 ../shared
add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../shared"
                 "${CMAKE_CURRENT_BINARY_DIR}/shared")

# ---------------------------------------------------------------------------
# 一律 -O0：清空各构建类型的默认优化 / NDEBUG，防止
# -DCMAKE_BUILD_TYPE=Release 时在 -O0 之后又追加 -O3 -DNDEBUG
# ---------------------------------------------------------------------------
foreach(_cfg DEBUG RELEASE RELWITHDEBINFO MINSIZEREL)
  set(CMAKE_C_FLAGS_${_cfg}   "" CACHE STRING "" FORCE)
  set(CMAKE_CXX_FLAGS_${_cfg} "" CACHE STRING "" FORCE)
endforeach()

# ---------------------------------------------------------------------------
# 路径 / 器件
# ---------------------------------------------------------------------------
set(MSPM0_SDK_ROOT
    "$ENV{HOME}/ti/mspm0_sdk_2_11_00_07" CACHE PATH "MSPM0 SDK 根目录")

# Core/ 目录：SysConfig 生成物 + 本地启动文件
#   Core/Src/*.c  Core/Inc/*.h  Core/device_linker.cmd  Core/device.cmd.genlibs ...
set(MSPM0_CORE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/Core")
set(MSPM0_CORE_SRC "${MSPM0_CORE_DIR}/Src")
set(MSPM0_CORE_INC "${MSPM0_CORE_DIR}/Inc")

# 器件相关（换芯片时改 DEVICE_DEFINE / DEVICE_FAMILY，并替换 Core/Src 下的启动文件）
set(DEVICE_DEFINE  __MSPM0G3507__)
set(DEVICE_FAMILY  mspm0g350x)                       # startup_mspm0g350x_ticlang.c
set(STARTUP_SRC
  "${MSPM0_CORE_SRC}/startup_${DEVICE_FAMILY}_ticlang.c"
)

# ---- 输入存在性检查：生成文件缺失时给出明确提示 ----
foreach(_f "${STARTUP_SRC}"
          "${MSPM0_CORE_SRC}/ti_msp_dl_config.c"
          "${MSPM0_CORE_INC}/ti_msp_dl_config.h"
          "${MSPM0_CORE_DIR}/device_linker.cmd"
          "${MSPM0_CORE_DIR}/device.cmd.genlibs")
  if(NOT EXISTS "${_f}")
    message(FATAL_ERROR
      "找不到文件: ${_f}\n"
      "SysConfig 生成文件由脚本生成，请先运行: ./syscfg-gen.sh")
  endif()
endforeach()

# 可执行目标（编译器/链接器配置全部在 cmake/mspm0_compiler.cmake 中）
add_executable(${PROJECT_NAME}
  User/main.cpp
  ${MSPM0_CORE_SRC}/ti_msp_dl_config.c
  ${STARTUP_SRC}
)

# ---- 纯硬件自检固件：只保留驱动 / 设备 / BSP / 测试入口 ----
target_sources(${PROJECT_NAME} PRIVATE
  User/Task/tsk_config_and_callback.cpp
  User/Task/tsk_mspm0g350x_it.c
  User/Driver/drv_systick.cpp
  User/Driver/drv_led.cpp
  User/Driver/drv_key.cpp
  User/Driver/drv_exti.cpp
  User/Driver/drv_buzzer.cpp
  User/Driver/drv_uart.cpp
  User/Driver/drv_spi.cpp
  User/Driver/drv_it_bridge.cpp
  User/Bsp/bsp.cpp
  User/Device/dev_motor.cpp
  User/Device/dev_icm42670.cpp
  User/Device/dev_midi.cpp
  User/Device/dev_music.cpp
  User/Driver/test/test_driver.cpp
  User/Driver/test/test_icm42670.cpp
  User/Driver/test/test_motor.cpp
  User/Driver/test/test_uart.cpp
)

target_include_directories(${PROJECT_NAME} PRIVATE
  User/Bsp
  User/Device
  User/Driver
  User/Task
)

target_link_libraries(${PROJECT_NAME} PRIVATE nuedc_shared)

include(cmake/mspm0_compiler.cmake)
mspm0_configure_target(${PROJECT_NAME})
