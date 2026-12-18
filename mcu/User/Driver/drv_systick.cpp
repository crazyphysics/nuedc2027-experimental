/**
 * @file drv_systick.cpp
 * @author lyh
 * @date 2026-11-20
 * @brief SysTick 自由运行计数器实现的微秒时基
 */
#include "drv_systick.h"

SysTick_Time_t SystemTime;

namespace
{

constexpr uint32_t kCounterMask = DRV_SYSTICK_COUNTER_MASK;

uint64_t accumulated_cycles = 0;
uint32_t last_cycle_count = 0;

// SysTick 是递减计数器，读到的就是剩余计数值
inline uint32_t ReadCycleCount()
{
    return SysTick->VAL & kCounterMask;
}

// 读出两次调用之间经过的周期数并累加。超过一个回绕周期(209 ms)没调用会丢数
inline void AccumulateCycles()
{
    const uint32_t current = ReadCycleCount();
    accumulated_cycles += (last_cycle_count - current) & kCounterMask;
    last_cycle_count = current;
}

inline uint64_t CpuClockHz()
{
    return static_cast<uint64_t>(CPUCLK_FREQ);
}

} // namespace

/**
 * @brief 启动 SysTick 自由运行计数器
 * @note 不开 TICKINT，所以不会进 SysTick_Handler，也不会影响 TIMG0 节拍
 */
void SysTick_Init(void)
{
    SysTick->CTRL = 0;
    SysTick->LOAD = kCounterMask;
    SysTick->VAL = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;

    last_cycle_count = ReadCycleCount();
    accumulated_cycles = 0;

    SystemTime.s = 0;
    SystemTime.ms = 0;
    SystemTime.us = 0;
}

void SysTick_Reset(void)
{
    last_cycle_count = ReadCycleCount();
    accumulated_cycles = 0;

    SystemTime.s = 0;
    SystemTime.ms = 0;
    SystemTime.us = 0;
}

void SysTick_Accumulate(void)
{
    AccumulateCycles();
}

void SysTick_Update(void)
{
    SysTick_Accumulate();

    const uint64_t cpu_freq = CpuClockHz();
    SystemTime.s = accumulated_cycles / cpu_freq;
    SystemTime.ms = accumulated_cycles / (cpu_freq / 1000u);
    SystemTime.us = accumulated_cycles / (cpu_freq / 1000000u);
}

uint64_t SysTick_GetCurrentTimeS(void)
{
    SysTick_Update();
    return SystemTime.s;
}

uint64_t SysTick_GetCurrentTimeMs(void)
{
    SysTick_Update();
    return SystemTime.ms;
}

uint64_t SysTick_GetCurrentTimeUs(void)
{
    SysTick_Update();
    return SystemTime.us;
}

/**
 * @brief 两次调用之间经过的时间(秒)
 * @param cnt_last 上一次的计数器原始值，调用后更新为本次值
 * @note SysTick 递减，所以用 (上次 - 本次) & 掩码
 */
float SysTick_GetDeltaT(uint32_t *cnt_last)
{
    const uint32_t cnt_now = ReadCycleCount();
    const float dt = static_cast<float>((*cnt_last - cnt_now) & kCounterMask) /
                     static_cast<float>(CPUCLK_FREQ);
    *cnt_last = cnt_now;

    SysTick_Update();
    return dt;
}

double SysTick_GetDeltaT64(uint32_t *cnt_last)
{
    const uint32_t cnt_now = ReadCycleCount();
    const double dt = static_cast<double>((*cnt_last - cnt_now) & kCounterMask) /
                      static_cast<double>(CPUCLK_FREQ);
    *cnt_last = cnt_now;

    SysTick_Update();
    return dt;
}

/**
 * @brief 非阻塞微秒级超时检查
 * @note 时间戳是 uint32 微秒，约 71.6 min 回绕；无符号减法自动处理回绕
 */
bool Is_Timer_ExpiredUs(SoftTimer_t *timer, Expire_Status status)
{
    const uint32_t current_time = static_cast<uint32_t>(SysTick_GetCurrentTimeUs());
    const uint32_t delta = current_time - timer->start_time;

    if (delta >= timer->expire_time)
    {
        // 用 += 而不是 = 当前时间，可以补偿函数调用的微小抖动
        if (status == Expire_Loop)
        {
            timer->start_time += timer->expire_time;
        }
        return true;
    }
    return false;
}
