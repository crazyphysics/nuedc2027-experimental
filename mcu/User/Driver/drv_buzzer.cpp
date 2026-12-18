/**
 * @file    drv_buzzer.cpp
 * @author  lyh
 * @date    2026-11-20
 * @brief   蜂鸣器驱动实现
 */
#include "drv_buzzer.h"

namespace drv
{

// ----------------------------- BuzzerActive -----------------------------

bool BuzzerActive::GetOnState() const
{
    return level_ == Level::High;
}

bool BuzzerActive::GetOffState() const
{
    return level_ == Level::Low;
}

void BuzzerActive::Init()
{
    // 引脚本身由 SysConfig 配好, 这里只管上电别响
    Off();
}

void BuzzerActive::On()
{
    is_on_ = true;
    if (GetOnState())
    {
        DL_GPIO_setPins(gpio_port_, gpio_pin_);
    }
    else
    {
        DL_GPIO_clearPins(gpio_port_, gpio_pin_);
    }
}

void BuzzerActive::Off()
{
    is_on_ = false;
    if (GetOffState())
    {
        DL_GPIO_setPins(gpio_port_, gpio_pin_);
    }
    else
    {
        DL_GPIO_clearPins(gpio_port_, gpio_pin_);
    }
}

// ----------------------------- BuzzerPassive ----------------------------

/**
 * @brief 取定时器的计数时钟
 *
 * MSPM0 的定时器时钟 = 时钟源 / (分频比 * (预分频 + 1))。
 * 分频比寄存器编码是 "DIV_BY_n 的字段值 = n-1", 所以 +1 即真实分频。
 * SDK 没有查询 BUSCLK 频率的 API, 默认用 DRV_BUSCLK_HZ(CPUCLK_FREQ)。
 */
uint32_t BuzzerPassive::GetCounterClockHz() const
{
    DL_Timer_ClockConfig config;
    DL_Timer_getClockConfig(htim_, &config);

    uint32_t source_hz = base_clock_hz_;
    switch (config.clockSel)
    {
    case DL_TIMER_CLOCK_BUSCLK:
        source_hz = base_clock_hz_;
        break;

    case DL_TIMER_CLOCK_2X_BUSCLK:
        source_hz = base_clock_hz_ * 2u;
        break;

    case DL_TIMER_CLOCK_MFCLK:
        source_hz = 4000000u;
        break;

    case DL_TIMER_CLOCK_LFCLK:
        source_hz = 32768u;
        break;

    default:
        source_hz = base_clock_hz_;
        break;
    }

    const uint32_t divide_ratio = static_cast<uint32_t>(config.divideRatio) + 1u;
    const uint32_t prescale = static_cast<uint32_t>(config.prescale) + 1u;

    return source_hz / divide_ratio / prescale;
}

/**
 * @brief 由目标频率反算 ARR
 * 频率 = 计数时钟 / (ARR + 1)
 */
uint32_t BuzzerPassive::FreqToArr(uint32_t freq_hz) const
{
    if (freq_hz == 0)
    {
        freq_hz = 1;
    }

    uint32_t period = GetCounterClockHz() / freq_hz;

    // 限幅到 [kMinPeriod, kMaxArr + 1]
    if (period < kMinPeriod)
    {
        period = kMinPeriod;
    }
    if (period > kMaxArr + 1u)
    {
        period = kMaxArr + 1u;
    }

    return period - 1u;
}

/**
 * @brief 按当前 ARR 刷新比较值
 *
 * MSPM0 的 EDGE_ALIGN 是递减计数, 比较值与占空比的关系是
 *   CCV = round((100 - duty) * period / 100) - 1
 * 即恒低(静音)时 CCV = LOAD, 50% 时 CCV = period/2 - 1。
 */
void BuzzerPassive::UpdateCompare()
{
    const uint32_t load = DL_Timer_getLoadValue(htim_);
    const uint32_t period = load + 1u;

    uint32_t compare;
    if (is_on_)
    {
        compare = (period / 2u > 0u) ? (period / 2u - 1u) : 0u;
    }
    else
    {
        compare = load;
    }

    DL_Timer_setCaptureCompareValue(htim_, compare, tim_channel_);
}

void BuzzerPassive::Init()
{
    DL_Timer_startCounter(htim_);

    // 先把 ARR 配成默认发声频率
    DL_Timer_setLoadValue(htim_, FreqToArr(default_freq_));

    // 上电默认不响
    Off();
}

void BuzzerPassive::On()
{
    is_on_ = true;
    UpdateCompare();
}

void BuzzerPassive::Off()
{
    is_on_ = false;
    UpdateCompare();
}

/**
 * @brief 配置发声频率
 *
 * PSC 保持不动, 只改 ARR: ARR = 计数时钟 / 频率 - 1
 * 比较值同步改成一半, 保证占空比始终 50%。
 */
void BuzzerPassive::SetFrequency(uint32_t freq_hz)
{
    if (freq_hz < GetMinFrequency())
    {
        freq_hz = GetMinFrequency();
    }
    if (freq_hz > GetMaxFrequency())
    {
        freq_hz = GetMaxFrequency();
    }

    DL_Timer_setLoadValue(htim_, FreqToArr(freq_hz));
    UpdateCompare();
}

uint32_t BuzzerPassive::GetMinFrequency() const
{
    // ARR 取满时频率最低
    return GetCounterClockHz() / (kMaxArr + 1u);
}

uint32_t BuzzerPassive::GetMaxFrequency() const
{
    // 一个周期至少要 2 个计数才能维持 50% 占空比
    return GetCounterClockHz() / kMinPeriod;
}

uint32_t BuzzerPassive::GetFrequency() const
{
    // 直接按硬件里的 ARR 换算, 保证读到的是真实发声频率
    const uint32_t period = DL_Timer_getLoadValue(htim_) + 1u;
    return GetCounterClockHz() / period;
}

} // namespace drv
