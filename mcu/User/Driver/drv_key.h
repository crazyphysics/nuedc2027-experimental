/**
 * @file    drv_key.h
 * @author  lyh
 * @date    2026-11-20
 * @brief   按键驱动(轮询消抖), 接口与 STM32 版一致
 */
#ifndef DRV_KEY_H
#define DRV_KEY_H

#include "ti_msp_dl_config.h"

namespace drv
{

class Key
{
public:
    enum class Status
    {
        Release,
        Press,
        Debounce,
    };

    enum class TrigLevel
    {
        Low = 0,
        High,
    };

    Key(GPIO_Regs *gpio_port, uint32_t gpio_pin, TrigLevel trig_level)
        : gpio_port_(gpio_port), gpio_pin_(gpio_pin), trig_level_(trig_level)
    {}

    Key() = delete;

    void Init(uint32_t debounce_count);

    // 设置消抖计数
    void SetDebounce(uint32_t debounce_count) { debounce_count_ = debounce_count; }

    bool IsPressed() const { return is_pressed_; }
    Status GetStatus() const { return status_; }
    uint32_t GetDebounce() const { return debounce_count_; }

    // 周期调用(建议 1 ms)
    void TimerPollingCallback();

protected:
    GPIO_Regs *gpio_port_;
    uint32_t gpio_pin_;
    TrigLevel trig_level_;
    uint32_t debounce_count_ = 10;

    uint32_t curr_count_ = 0;
    Status status_ = Status::Release;
    bool is_pressed_ = false;

    void Fsm();
    bool GetRawPressed();
};

} // namespace drv

#endif // DRV_KEY_H
