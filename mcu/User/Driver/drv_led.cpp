/**
 * @file    drv_led.cpp
 * @author  lyh
 * @date    2026-11-20
 * @brief   LED 驱动实现
 *
 * MSPM0 的 PWM(EDGE_ALIGN) 是递减计数, 输出在 load 事件置高、在比较匹配时置低,
 * 所以高电平时间 = (LOAD - CCV), 与 STM32 的 "CNT < CCR 输出高" 相反。
 * 对外行为(On/Off/亮度语义)保持与 STM32 版完全一致, 换算全部在这里完成。
 */
#include "drv_led.h"

namespace drv
{

bool Led::GetLightState() const
{
    return light_level_ == LightLevel::High;
}

bool Led::GetOffState() const
{
    return light_level_ == LightLevel::Low;
}

bool Led::LevelToState(LightLevel level) const
{
    return level == light_level_ ? GetLightState() : GetOffState();
}

Led::LightLevel Led::StateToLevel(bool state) const
{
    // 这里返回的 High 表示 "点亮", 与引脚电平无关
    return state == GetLightState() ? LightLevel::High : LightLevel::Low;
}

uint32_t Led::GetPeriod() const
{
    return DL_Timer_getLoadValue(htim_) + 1u;
}

/**
 * @brief 高电平占比换算成比较值
 *
 * SysConfig 的换算关系(EDGE_ALIGN 递减计数):
 *   CCV = round((100 - duty) * period / 100) - 1
 * 即 duty=0 -> CCV=LOAD(恒低), duty=100 -> CCV=0(恒高)。
 */
uint32_t Led::HighPercentToCompare(float high_percent) const
{
    if (high_percent <= 0.0f)
    {
        return DL_Timer_getLoadValue(htim_);
    }
    if (high_percent >= 100.0f)
    {
        return 0;
    }

    const uint32_t period = GetPeriod();
    int32_t compare = static_cast<int32_t>(
        ((100.0f - high_percent) * static_cast<float>(period)) / 100.0f + 0.5f) - 1;

    if (compare < 0)
    {
        compare = 0;
    }
    if (static_cast<uint32_t>(compare) > DL_Timer_getLoadValue(htim_))
    {
        compare = static_cast<int32_t>(DL_Timer_getLoadValue(htim_));
    }
    return static_cast<uint32_t>(compare);
}

float Led::GetHighPercent() const
{
    const uint32_t period = GetPeriod();
    if (period == 0)
    {
        return 0.0f;
    }

    uint32_t compare = DL_Timer_getCaptureCompareValue(htim_, tim_channel_);
    if (compare > DL_Timer_getLoadValue(htim_))
    {
        compare = DL_Timer_getLoadValue(htim_);
    }

    // 高电平计数 = LOAD - CCV, 约占 period 个计数
    return static_cast<float>(DL_Timer_getLoadValue(htim_) - compare) * 100.0f /
           static_cast<float>(period);
}

// 点亮: 低电平点亮时输出恒低(duty=0), 高电平点亮时输出恒高(duty=100)
uint32_t Led::GetLightCompare() const
{
    return HighPercentToCompare(light_level_ == LightLevel::Low ? 0.0f : 100.0f);
}

// 熄灭: 与点亮相反
uint32_t Led::GetOffCompare() const
{
    return HighPercentToCompare(light_level_ == LightLevel::Low ? 100.0f : 0.0f);
}

void Led::Init()
{
    if (method_ == Method::Gpio)
    {
        Off();
    }
    else
    {
        // SysConfig 里通常已启动, 这里再启动一次是幂等的
        DL_Timer_startCounter(htim_);
        Off();
    }
}

float Led::GetBrightnessPercent() const
{
    if (method_ == Method::Pwm)
    {
        const float high_percent = GetHighPercent();
        // 低电平点亮时, 高电平占比越大反而越暗
        return light_level_ == LightLevel::Low ? 100.0f - high_percent : high_percent;
    }

    // GPIO 方式下 Led 按契约一定是输出引脚, 读输出寄存器(DOUT)。
    // 不能用 DL_GPIO_readPins(): MSPM0 输出引脚默认关闭输入缓冲(INENA=0), DIN 恒为 0。
    const bool pin_high = (gpio_port_->DOUT31_0 & gpio_pin_) != 0;
    const bool is_lit = StateToLevel(pin_high) == LightLevel::High;
    return is_lit ? 100.0f : 0.0f;
}

void Led::Off()
{
    if (method_ == Method::Pwm)
    {
        DL_Timer_setCaptureCompareValue(htim_, GetOffCompare(), tim_channel_);
    }
    else
    {
        const bool level = GetOffState();
        if (level)
        {
            DL_GPIO_setPins(gpio_port_, gpio_pin_);
        }
        else
        {
            DL_GPIO_clearPins(gpio_port_, gpio_pin_);
        }
    }
}

void Led::On()
{
    if (method_ == Method::Pwm)
    {
        DL_Timer_setCaptureCompareValue(htim_, GetLightCompare(), tim_channel_);
    }
    else
    {
        const bool level = GetLightState();
        if (level)
        {
            DL_GPIO_setPins(gpio_port_, gpio_pin_);
        }
        else
        {
            DL_GPIO_clearPins(gpio_port_, gpio_pin_);
        }
    }
}

void Led::SetBrightnessPercent(float brightness_percent)
{
    if (method_ != Method::Pwm)
    {
        return;
    }

    if (brightness_percent < 0.0f)
    {
        brightness_percent = 0.0f;
    }
    if (brightness_percent > 100.0f)
    {
        brightness_percent = 100.0f;
    }

    // 换算成 "输出为高的时间占比": 低电平点亮时要反过来
    const float high_percent = (light_level_ == LightLevel::Low) ? 100.0f - brightness_percent
                                                                : brightness_percent;
    DL_Timer_setCaptureCompareValue(htim_, HighPercentToCompare(high_percent), tim_channel_);
}

} // namespace drv
