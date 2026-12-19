/**
 * @file tsk_config_and_callback.cpp
 * @author lyh
 * @date 2026-11-15
 * @brief 任务层: 板级初始化、周期分频与回调注册
 */
#include "tsk_config_and_callback.h"

#include "bsp.h"
#include "drv_systick.h"
#include "ita_robot.h"
#include "ti_msp_dl_config.h"

extern "C" void DrvTestInit(void) __attribute__((weak));
extern "C" void DrvTestLoop(void) __attribute__((weak));

namespace
{

constexpr uint32_t kControlDivider = 10;        // 1 ms * 10 = 10 ms

Robot robot;

void OnTimer1ms()
{
    robot.Tim1msCalculateCallback();

    static uint32_t divider = 0;
    static uint64_t last_us = SysTick_GetCurrentTimeUs();

    if (++divider < kControlDivider)
    {
        return;
    }
    divider = 0;

    const uint64_t now_us = SysTick_GetCurrentTimeUs();
    const float dt_s = static_cast<float>(now_us - last_us) / 1000000.0f;
    last_us = now_us;

    robot.TimCalculatePeriodElapsedCallback(dt_s);
}

void OnUartCommRx(uint8_t *data, uint16_t length)
{
    robot.UartCommRxCallback(data, length);
}

} // namespace

void TaskInit()
{
    BspInit();

    // 先注册节拍, 使 Robot::Init() 中的上电校准 LED 闪烁可见
    TimRegister1msCallback(OnTimer1ms);

    robot.Init();

    uart_comm.SetRxCallback(OnUartCommRx);
    uart_comm.SetRxModeInterrupt(1);

    // if (DrvTestInit != nullptr)
    // {
    //     DrvTestInit();
    // }
}

void TaskLoop()
{
    robot.TaskLoop();

    // if (DrvTestLoop != nullptr)
    // {
    //     DrvTestLoop();
    // }
}
