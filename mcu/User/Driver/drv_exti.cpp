/**
 * @file drv_exti.cpp
 * @author lyh
 * @date 2026-11-20
 * @brief GPIO 中断分发实现
 */
#include "drv_exti.h"

namespace drv
{

Exti *Exti::instances_[Exti::kMaxInstances] = {};

Exti::Exti(GPIO_Regs *gpio_port, uint32_t gpio_pin)
    : gpio_port_(gpio_port), gpio_pin_(gpio_pin)
{
    RegisterInstance(gpio_port, gpio_pin, this);
}

void Exti::RegisterInstance(GPIO_Regs *gpio_port, uint32_t gpio_pin, Exti *self)
{
    // 引脚掩码为 0 表示该设备没有中断引脚
    if (gpio_port == nullptr || gpio_pin == 0)
    {
        return;
    }

    for (auto &slot : instances_)
    {
        if (slot == nullptr)
        {
            slot = self;
            return;
        }
    }

    // 无槽位, 静默丢弃, 一般不会发生, 除非 kMaxInstances 太小
}

void Exti::RegisterCallback(Callback cb)
{
    callback_ = cb;

    if (callback_ == nullptr)
    {
        DL_GPIO_disableInterrupt(gpio_port_, gpio_pin_);
        return;
    }

    // 清掉可能残留的挂起标志后再打开中断
    DL_GPIO_clearInterruptStatus(gpio_port_, gpio_pin_);
    DL_GPIO_enableInterrupt(gpio_port_, gpio_pin_);
}

uint32_t Exti::RegisteredMask(GPIO_Regs *gpio_port)
{
    uint32_t mask = 0;
    for (auto *inst : instances_)
    {
        if (inst != nullptr && inst->gpio_port_ == gpio_port)
        {
            mask |= inst->gpio_pin_;
        }
    }
    return mask;
}

void Exti::HandleIrq(GPIO_Regs *gpio_port, uint32_t gpio_pin)
{
    for (auto *inst : instances_)
    {
        if (inst != nullptr && inst->gpio_port_ == gpio_port && (gpio_pin & inst->gpio_pin_) != 0 &&
            inst->callback_ != nullptr)
        {
            inst->callback_(inst->gpio_pin_);
        }
    }
}

void Exti::HandlePending(GPIO_Regs *gpio_port)
{
    const uint32_t registered = RegisteredMask(gpio_port);
    if (registered == 0)
    {
        return;
    }

    // 只看已登记引脚, 未登记的(QEI 等)保持挂起
    const uint32_t pending =
        DL_GPIO_getEnabledInterruptStatus(gpio_port, registered) & registered;
    if (pending == 0)
    {
        return;
    }

    // 先清标志再回调, 回调里即使引脚再次变化也不会丢
    DL_GPIO_clearInterruptStatus(gpio_port, pending);

    for (auto *inst : instances_)
    {
        if (inst != nullptr && inst->gpio_port_ == gpio_port &&
            (pending & inst->gpio_pin_) != 0 && inst->callback_ != nullptr)
        {
            inst->callback_(inst->gpio_pin_);
        }
    }
}

} // namespace drv
