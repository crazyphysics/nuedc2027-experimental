/**
 * @file drv_exti.h
 * @author lyh
 * @date 2026-11-20
 * @brief GPIO 外部中断分发: 一个引脚一个实例, 结构参考 drv_uart / drv_can
 *
 * MSPM0 没有 STM32 那种 EXTI 线, 同一端口的所有引脚共用一个 GPIO 中断
 * (G3507 上 GPIOA/GPIOB 都属于 GROUP1), 且 ISR 符号(GROUP1_IRQHandler)
 * 已经由 SysConfig 生成在 tsk_mspm0g350x_it.c 里。本驱动因此只做两件事:
 *   1. 按 (端口, 引脚) 登记实例和回调;
 *   2. 提供 HandlePending()/HandleIrq(), 由 GROUP1_IRQHandler 调用分发。
 *
 * 边沿/上下拉仍由 SysConfig 配好, 本驱动只负责打开该引脚的中断使能并分发。
 */
#ifndef DRV_EXTI_H
#define DRV_EXTI_H

#include "ti_msp_dl_config.h"

namespace drv
{

class Exti
{
public:
    /**
     * @brief 回调签名
     * @param gpio_pin 触发中断的引脚掩码(DL_GPIO_PIN_x)
     * @note 在中断上下文执行
     */
    using Callback = void (*)(uint32_t gpio_pin);

    /**
     * @brief 构造并登记一个中断引脚
     * @param gpio_port 引脚所在端口(GPIOA/GPIOB)
     * @param gpio_pin  引脚掩码, 传 0 表示该设备没有中断引脚, 不登记
     */
    explicit Exti(GPIO_Regs *gpio_port, uint32_t gpio_pin);

    Exti() = delete;
    Exti(const Exti &) = delete;
    Exti &operator=(const Exti &) = delete;

    /**
     * @brief 注册回调, 允许为 nullptr
     * @note 注册非空回调时顺带清标志并打开该引脚的中断使能
     */
    void RegisterCallback(Callback cb);

    uint32_t GetPin() const { return gpio_pin_; }
    GPIO_Regs *GetPort() const { return gpio_port_; }

    /**
     * @brief 分发指定引脚的中断(引脚中断标志应由调用方已清除)
     * @note 由 ISR 调用的 C 入口见 drv_it_bridge.h
     */
    static void HandleIrq(GPIO_Regs *gpio_port, uint32_t gpio_pin);

    /**
     * @brief 把该端口上"已登记实例"的挂起中断全部分发并清标志
     * @note 未登记的引脚(例如编码器的 QEI 引脚)保持挂起, 留给原有 ISR 逻辑
     */
    static void HandlePending(GPIO_Regs *gpio_port);

protected:
    GPIO_Regs *gpio_port_;
    uint32_t gpio_pin_;
    Callback callback_ = nullptr;

    static constexpr uint8_t kMaxInstances = 16;
    static Exti *instances_[kMaxInstances];

    // 找一个空槽位登记自己; 引脚掩码为 0 或槽位已满时静默忽略
    static void RegisterInstance(GPIO_Regs *gpio_port, uint32_t gpio_pin, Exti *self);
    // 该端口上所有已登记实例的引脚掩码并集
    static uint32_t RegisteredMask(GPIO_Regs *gpio_port);
};

} // namespace drv

#endif // DRV_EXTI_H
