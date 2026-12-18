/**
 * @file drv_systick.h
 * @author lyh
 * @date 2026-11-20
 * @brief 微秒级时基 / 阻塞延时 / 软件定时器
 *
 * MSPM0G3507 是 Cortex-M0+，没有 DWT 周期计数器，无法照搬 STM32 上
 * DWT->CYCCNT 的做法。这里改用 SysTick 的 24 位递减计数器：
 *   - 只开计数器，不开中断（TICKINT=0），不占用 SysTick_Handler；
 *   - 每次读取时累加 "上次值 - 当前值" 得到单调的周期数；
 *   - 24 位计数器约 209.7 ms（80 MHz）回绕一次，内部按掩码处理。
 *
 * 接口语义与 STM32 版 drv_dwt 一一对应，仅前缀由 DWT_ 改为 SysTick_。
 */
#ifndef DRV_SYSTICK_H
#define DRV_SYSTICK_H

#include "ti_msp_dl_config.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    uint64_t s;
    uint64_t ms;
    uint64_t us;
} SysTick_Time_t;

typedef struct
{
    uint32_t start_time;  // 上次触发的时间点(us)
    uint32_t expire_time; // 设定的间隔时间(us)
} SoftTimer_t;

enum Expire_Status
{
    // 只使用一次
    Expire_Once = 0,
    // 循环使用
    Expire_Loop = 1
};

// SysTick 计数器是 24 位
#define DRV_SYSTICK_COUNTER_MASK 0x00FFFFFFUL

#if defined(__GNUC__) || defined(__clang__) || defined(__TI_COMPILER_VERSION__)
#define DRV_SYSTICK_INLINE __attribute__((always_inline)) static inline
#else
#define DRV_SYSTICK_INLINE static inline
#endif

// 启动 SysTick 自由运行计数器并清零
void SysTick_Init(void);
// 时间戳归零，从 0 重新开始计数
void SysTick_Reset(void);
// 把硬件计数累加到软件时间戳（所有 Get 函数内部自动调用）
void SysTick_Update(void);
// 只把经过的周期数累加进时基，不做单位换算（供延时函数使用）
void SysTick_Accumulate(void);
uint64_t SysTick_GetCurrentTimeS(void);
uint64_t SysTick_GetCurrentTimeMs(void);
uint64_t SysTick_GetCurrentTimeUs(void);
float SysTick_GetDeltaT(uint32_t *cnt_last);
double SysTick_GetDeltaT64(uint32_t *cnt_last);

/**
 * @brief 阻塞式微秒级延时
 * @note 写成 always_inline 是为了消掉函数调用开销；实测 -O0 下
 *       非 inline 版本每次调用会多出约 3 us，短延时误差明显。
 *       延时语义是"至少等待 N us"。
 */
DRV_SYSTICK_INLINE void SysTick_DelayUs(uint32_t us)
{
    if (us == 0u)
    {
        return;
    }

    const uint32_t cycles_per_us = CPUCLK_FREQ / 1000000u;

    // 常见情况: 不超过 100 ms 的延时。走这条最少局部变量的路径,
    // 避免 -O0 下 inline 体被塞进大量栈读写而把短延时拉长。
    if (us <= 100000u)
    {
        const uint32_t cycles = us * cycles_per_us;
        const uint32_t start = SysTick->VAL & DRV_SYSTICK_COUNTER_MASK;

        while (((start - (SysTick->VAL & DRV_SYSTICK_COUNTER_MASK)) &
                DRV_SYSTICK_COUNTER_MASK) < cycles)
        {
        }
        return;
    }

    // 长延时: 按 100 ms 分块, 每块结束后记入全局时基, 防止 24 位计数回绕丢数
    uint32_t remain = us;
    while (remain > 0u)
    {
        uint32_t chunk = (remain > 100000u) ? 100000u : remain;
        uint32_t cycles = chunk * cycles_per_us;
        uint32_t start = SysTick->VAL & DRV_SYSTICK_COUNTER_MASK;

        while (((start - (SysTick->VAL & DRV_SYSTICK_COUNTER_MASK)) &
                DRV_SYSTICK_COUNTER_MASK) < cycles)
        {
        }

        SysTick_Accumulate();
        remain -= chunk;
    }
}

// 阻塞式毫秒级延时
DRV_SYSTICK_INLINE void SysTick_DelayMs(uint32_t ms)
{
    while (ms > 100u)
    {
        SysTick_DelayUs(100000u);
        ms -= 100u;
    }
    SysTick_DelayUs(ms * 1000u);
}

// 阻塞式秒级延时
DRV_SYSTICK_INLINE void SysTick_DelayS(uint32_t s)
{
    while (s > 0u)
    {
        SysTick_DelayMs(1000u);
        s--;
    }
}

/**
 * @brief 非阻塞微秒级超时检查
 * @param timer  : 定时器结构体指针，需提前设置 expire_time
 * @param status : Expire_Loop 到期后补偿时间基准，Expire_Once 到期后不再更新
 * @return true 已达到或超过设定的超时时间
 */
#ifdef __cplusplus
bool Is_Timer_ExpiredUs(SoftTimer_t *timer, Expire_Status status = Expire_Loop);
#else
bool Is_Timer_ExpiredUs(SoftTimer_t *timer, Expire_Status status);
#endif

// 调试器可直接观察的累计时间
extern SysTick_Time_t SystemTime;

#ifdef __cplusplus
}
#endif

#endif // DRV_SYSTICK_H
