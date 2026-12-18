/**
 * @file tsk_config_and_callback.cpp
 * @author lyh
 * @date 2026-12-11
 * @brief 硬件自检任务层: 板级初始化后依次运行驱动自检与 IMU 自检
 *
 * 本工程是纯硬件测试固件, 不包含差速底盘、蓝牙控制、MIDI 等应用层。
 * 测试结果写入各测试文件的全局数组, 用 J-Link 直接读内存查看。
 */
#include "tsk_config_and_callback.h"

#include "bsp.h"

extern "C" void DrvTestInit(void) __attribute__((weak));
extern "C" void ImuTestInit(void) __attribute__((weak));
extern "C" void MotorTestLoop(void) __attribute__((weak));
extern "C" void UartTestLoop(void) __attribute__((weak));

void TaskInit()
{
    // 板级外设全部初始化: LED/KEY/蜂鸣器/SPI/UART/电机/编码器
    BspInit();

    // 驱动层自检(弱符号, 测试文件未参与编译时自动跳过)
    if (DrvTestInit != nullptr)
    {
        DrvTestInit();
    }

    // IMU 自检
    if (ImuTestInit != nullptr)
    {
        ImuTestInit();
    }
}

void TaskLoop()
{
    if (MotorTestLoop != nullptr)
    {
        MotorTestLoop();
    }

    if (UartTestLoop != nullptr)
    {
        UartTestLoop();
    }
}
