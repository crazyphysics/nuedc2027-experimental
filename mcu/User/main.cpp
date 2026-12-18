#include "tsk_config_and_callback.h"
#include "ti_msp_dl_config.h"

/* 使能 syscfg 已配置的中断，ISR 见 Core/Src/mspm0g350x_it.c */
static void InterruptInit(void)
{
    NVIC_EnableIRQ(GPIO_QEI_INT_IRQN);           /* GROUP1: E1A/E1B/E2A/E2B */
    NVIC_EnableIRQ(TIMER_0_INST_INT_IRQN);       /* TIMG0 1 ms 节拍 */
    NVIC_EnableIRQ(I2C_EEPROM_INST_INT_IRQN);    /* I2C0 EEPROM */
    NVIC_EnableIRQ(UART3_INST_INT_IRQN);         /* UART3 */
    NVIC_EnableIRQ(UART_COMM_INST_INT_IRQN);     /* UART2 */
    NVIC_EnableIRQ(UART_BLE_INST_INT_IRQN);      /* UART1（DMA） */
    NVIC_EnableIRQ(DMA_INT_IRQn);                /* DMA CH0 */
}

int main(void)
{
    SYSCFG_DL_init();
    InterruptInit();

    TaskInit();

    while (1) 
    {
        TaskLoop();
    }
}
