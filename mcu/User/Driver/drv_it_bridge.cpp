/**
 * @file drv_it_bridge.cpp
 * @author lyh
 * @date 2026-11-20
 * @brief 把 C 入口转接到 C++ 驱动
 */
#include "drv_it_bridge.h"

#include "drv_exti.h"
#include "drv_spi.h"
#include "drv_uart.h"

extern "C" void Drv_Uart_HandleInterrupt(UART_Regs *huart)
{
    drv::Uart::HandleInterrupt(huart);
}

extern "C" void Drv_Spi_HandleDmaComplete(uint8_t channel)
{
    drv::Spi::HandleDmaComplete(channel);
}

extern "C" void Drv_Spi_HandleTxEmpty(SPI_Regs *hspi)
{
    drv::Spi::HandleTxEmpty(hspi);
}

extern "C" void Drv_Exti_HandlePending(GPIO_Regs *gpio_port)
{
    drv::Exti::HandlePending(gpio_port);
}

extern "C" void Drv_Exti_HandleIrq(GPIO_Regs *gpio_port, uint32_t gpio_pin)
{
    drv::Exti::HandleIrq(gpio_port, gpio_pin);
}
