/**
 * @file drv_it_bridge.h
 * @author lyh
 * @date 2026-11-20
 * @brief 驱动中断分发入口的 C 语言桥接
 *
 * tsk_mspm0g350x_it.c 是 C 文件, 不能包含带 namespace/class 的 C++ 头。
 * 这里提供纯 C 的声明, 由 drv_it_bridge.cpp 转接到 drv::Uart / drv::Spi / drv::Exti。
 * ISR 文件只需要 #include "drv_it_bridge.h"。
 */
#ifndef DRV_IT_BRIDGE_H
#define DRV_IT_BRIDGE_H

#include "ti_msp_dl_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief UART 中断统一入口, 在 UARTx_IRQHandler 开头调用
 * @note 驱动会一次处理完所有挂起中断, 之后的 switch 只会读到 NO_INTERRUPT
 */
void Drv_Uart_HandleInterrupt(UART_Regs *huart);

/**
 * @brief SPI DMA 通道完成入口
 * @param channel DMA 通道号(SysConfig 分配的 CH2/CH3)
 */
void Drv_Spi_HandleDmaComplete(uint8_t channel);

/**
 * @brief SPI TX FIFO 空入口(软件片选时用于确认总线空闲)
 */
void Drv_Spi_HandleTxEmpty(SPI_Regs *hspi);

/**
 * @brief 分发某个端口的全部已登记 GPIO 中断
 * @note 在 GROUP1_IRQHandler 开头调用; 未登记的引脚保持挂起
 */
void Drv_Exti_HandlePending(GPIO_Regs *gpio_port);

/**
 * @brief 分发指定引脚的 GPIO 中断
 */
void Drv_Exti_HandleIrq(GPIO_Regs *gpio_port, uint32_t gpio_pin);

#ifdef __cplusplus
}
#endif

#endif // DRV_IT_BRIDGE_H
