/**
 * @file    drv_key.cpp
 * @author  lyh
 * @date    2026-11-20
 * @brief   按键驱动实现
 */
#include "drv_key.h"

namespace drv
{

void Key::Init(uint32_t debounce_count)
{
    debounce_count_ = debounce_count;
    curr_count_ = 0;

    // 读取初始状态
    if (GetRawPressed())
    {
        status_ = Status::Press;
        is_pressed_ = true;
    }
    else
    {
        status_ = Status::Release;
        is_pressed_ = false;
    }
}

void Key::Fsm()
{
    const bool key_pressed = GetRawPressed();

    switch (status_)
    {
    case Status::Release:
        // 释放状态: 若按下进入消抖
        if (key_pressed)
        {
            status_ = Status::Debounce;
            curr_count_ = 0;
        }
        break;

    case Status::Press:
        // 按下状态: 若松开进入消抖
        if (!key_pressed)
        {
            status_ = Status::Debounce;
            curr_count_ = 0;
        }
        break;

    case Status::Debounce:
        // 消抖状态: 计数达到阈值后才认可真实状态
        if (++curr_count_ >= debounce_count_)
        {
            curr_count_ = 0;
            if (key_pressed)
            {
                status_ = Status::Press;
                is_pressed_ = true;
            }
            else
            {
                status_ = Status::Release;
                is_pressed_ = false;
            }
        }
        break;

    default:
        break;
    }
}

void Key::TimerPollingCallback()
{
    Fsm();
}

bool Key::GetRawPressed()
{
    const bool pin_high = (DL_GPIO_readPins(gpio_port_, gpio_pin_) & gpio_pin_) != 0;
    return (trig_level_ == TrigLevel::High) ? pin_high : !pin_high;
}

} // namespace drv
