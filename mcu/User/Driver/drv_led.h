/**
 * @file    drv_led.h
 * @author  lyh
 * @date    2026-11-20
 * @brief   LED 驱动(GPIO 直接控制 / PWM 调光), 接口与 STM32 版一致
 *
 * MSPM0 侧的类型替换:
 *   GPIO_TypeDef*  + uint16_t        -> GPIO_Regs* + uint32_t(DL_GPIO_PIN_x)
 *   TIM_HandleTypeDef* + TIM_CHANNEL -> GPTIMER_Regs* + DL_TIMER_CC_x_INDEX
 *   GPIO_PinState                    -> bool(true = 高电平)
 */
#ifndef DRV_LED_H
#define DRV_LED_H

#include "ti_msp_dl_config.h"

namespace drv
{

class Led
{
public:
    // 点亮电平: light_level_ 是点亮时引脚的电平
    enum class LightLevel
    {
        Low,
        High,
    };

    // GPIO 直接控制
    explicit Led(GPIO_Regs *gpio_port, uint32_t gpio_pin, LightLevel level)
        : gpio_port_(gpio_port), gpio_pin_(gpio_pin), light_level_(level), method_(Method::Gpio)
    {}

    // 可 PWM 调光, 默认低电平点亮
    explicit Led(GPTIMER_Regs *htim, DL_TIMER_CC_INDEX tim_channel,
                 LightLevel level = LightLevel::Low)
        : light_level_(level), htim_(htim), tim_channel_(tim_channel), method_(Method::Pwm)
    {}

    Led() = delete;

    void Init();

    void SetBrightnessPercent(float brightness_percent);
    void On();
    void Off();

    float GetBrightnessPercent() const;

protected:
    enum class Method
    {
        Pwm,
        Gpio,
    };

    GPIO_Regs *gpio_port_ = nullptr;
    uint32_t gpio_pin_ = 0;
    LightLevel light_level_ = LightLevel::Low;
    GPTIMER_Regs *htim_ = nullptr;
    DL_TIMER_CC_INDEX tim_channel_ = DL_TIMER_CC_0_INDEX;
    Method method_ = Method::Gpio;

    bool GetLightState() const;
    bool GetOffState() const;
    bool LevelToState(LightLevel level) const;
    LightLevel StateToLevel(bool state) const;

    // 一个完整 PWM 周期的计数(LOAD + 1)
    uint32_t GetPeriod() const;
    // 高电平占比 -> 比较值(内部按 MSPM0 递减计数换算)
    uint32_t HighPercentToCompare(float high_percent) const;
    // 当前比较值 -> 高电平占比
    float GetHighPercent() const;

    // PWM 方式下 点亮/熄灭 对应的比较值
    uint32_t GetLightCompare() const;
    uint32_t GetOffCompare() const;
};

} // namespace drv

#endif // DRV_LED_H
