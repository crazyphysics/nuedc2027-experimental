/**
 * @file tsk_mspm0g350x_it.c
 * @author lyh
 * @date 2026-11-15
 * @brief MSPM0G3507 中断服务函数，按 my_board.syscfg 已开启的中断生成
 *
 */
#include "ti_msp_dl_config.h"
#include "drv_it_bridge.h"

/* BSP 1 ms 节拍入口 (User/Bsp/bsp.cpp) */
extern void BspTimerIrq(void);

/******************************************************************************/
/*                 Cortex-M0+ Processor Interruption and Exception            */
/******************************************************************************/

void NMI_Handler(void)
{
  /* USER CODE BEGIN NonMaskableInt_IRQn 0 */

  /* USER CODE END NonMaskableInt_IRQn 0 */
  /* USER CODE BEGIN NonMaskableInt_IRQn 1 */
  while (1)
  {
  }
  /* USER CODE END NonMaskableInt_IRQn 1 */
}

void HardFault_Handler(void)
{
  /* USER CODE BEGIN HardFault_IRQn 0 */

  /* USER CODE END HardFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_HardFault_IRQn 0 */
    /* USER CODE END W1_HardFault_IRQn 0 */
  }
}

void SVC_Handler(void)
{
  /* USER CODE BEGIN SVCall_IRQn 0 */

  /* USER CODE END SVCall_IRQn 0 */
  /* USER CODE BEGIN SVCall_IRQn 1 */

  /* USER CODE END SVCall_IRQn 1 */
}

void PendSV_Handler(void)
{
  /* USER CODE BEGIN PendSV_IRQn 0 */

  /* USER CODE END PendSV_IRQn 0 */
  /* USER CODE BEGIN PendSV_IRQn 1 */

  /* USER CODE END PendSV_IRQn 1 */
}

/* 工程未配置 SysTick，保留空实现避免落到 Default_Handler */
void SysTick_Handler(void)
{
  /* USER CODE BEGIN SysTick_IRQn 0 */

  /* USER CODE END SysTick_IRQn 0 */
  /* USER CODE BEGIN SysTick_IRQn 1 */

  /* USER CODE END SysTick_IRQn 1 */
}

/******************************************************************************/
/* 外设中断服务函数                                                           */
/* 向量名见 startup_mspm0g350x_ticlang.c；IIDX 宏见 ti_msp_dl_config.h        */
/******************************************************************************/

/**
 * @brief GPIOA GROUP1 中断（QEI 四脚均在 PORTA）
 *
 * E1A = PA2、E1B = PA31、E2A = PA30、E2B = PA29, 均为双边沿
 */
void GROUP1_IRQHandler(void)
{
  /* USER CODE BEGIN GROUP1_IRQn 0 */
  /* 分发已用 drv::Exti 登记的引脚; 未登记的(QEI 四个引脚)保持挂起给下面的 switch */
  Drv_Exti_HandlePending(GPIOA);
  /* USER CODE END GROUP1_IRQn 0 */
  switch (DL_Interrupt_getPendingGroup(DL_INTERRUPT_GROUP_1))
  {
  case GPIO_QEI_INT_IIDX: /* GPIOA */
    switch (DL_GPIO_getPendingInterrupt(GPIOA))
    {
    case GPIO_QEI_E1A_IIDX: /* PA2 */
      /* USER CODE BEGIN GPIOA_E1A */
      /* USER CODE END GPIOA_E1A */
      break;
    case GPIO_QEI_E1B_IIDX: /* PA31 */
      /* USER CODE BEGIN GPIOA_E1B */
      /* USER CODE END GPIOA_E1B */
      break;
    case GPIO_QEI_E2A_IIDX: /* PA30 */
      /* USER CODE BEGIN GPIOA_E2A */
      /* USER CODE END GPIOA_E2A */
      break;
    case GPIO_QEI_E2B_IIDX: /* PA29 */
      /* USER CODE BEGIN GPIOA_E2B */
      /* USER CODE END GPIOA_E2B */
      break;
    default:
      break;
    }
    break;

  default:
    break;
  }
  /* USER CODE BEGIN GROUP1_IRQn 1 */

  /* USER CODE END GROUP1_IRQn 1 */
}

/**
 * @brief TIMER_0（TIMG0）1 ms 周期中断
 */
void TIMG0_IRQHandler(void)
{
  /* USER CODE BEGIN TIMG0_IRQn 0 */

  /* USER CODE END TIMG0_IRQn 0 */
  switch (DL_TimerG_getPendingInterrupt(TIMER_0_INST))
  {
  case DL_TIMERG_IIDX_ZERO:
    /* USER CODE BEGIN TIMG0_ZERO */
    BspTimerIrq();
    /* USER CODE END TIMG0_ZERO */
    break;
  default:
    break;
  }
  /* USER CODE BEGIN TIMG0_IRQn 1 */

  /* USER CODE END TIMG0_IRQn 1 */
}

/**
 * @brief I2C_EEPROM（I2C0）控制器中断
 */
void I2C0_IRQHandler(void)
{
  /* USER CODE BEGIN I2C0_IRQn 0 */

  /* USER CODE END I2C0_IRQn 0 */
  switch (DL_I2C_getPendingInterrupt(I2C_EEPROM_INST))
  {
  case DL_I2C_IIDX_CONTROLLER_ARBITRATION_LOST:
    /* USER CODE BEGIN I2C0_ARBITRATION_LOST */
    /* USER CODE END I2C0_ARBITRATION_LOST */
    break;
  case DL_I2C_IIDX_CONTROLLER_NACK:
    /* USER CODE BEGIN I2C0_NACK */
    /* USER CODE END I2C0_NACK */
    break;
  case DL_I2C_IIDX_CONTROLLER_RXFIFO_TRIGGER:
    /* USER CODE BEGIN I2C0_RXFIFO_TRIGGER */
    /* USER CODE END I2C0_RXFIFO_TRIGGER */
    break;
  case DL_I2C_IIDX_CONTROLLER_RX_DONE:
    /* USER CODE BEGIN I2C0_RX_DONE */
    /* USER CODE END I2C0_RX_DONE */
    break;
  case DL_I2C_IIDX_CONTROLLER_TX_DONE:
    /* USER CODE BEGIN I2C0_TX_DONE */
    /* USER CODE END I2C0_TX_DONE */
    break;
  default:
    break;
  }
  /* USER CODE BEGIN I2C0_IRQn 1 */

  /* USER CODE END I2C0_IRQn 1 */
}

/**
 * @brief UART3 中断（RX / RX_TIMEOUT_ERROR）
 */
void UART3_IRQHandler(void)
{
  /* USER CODE BEGIN UART3_IRQn 0 */
  Drv_Uart_HandleInterrupt(UART3_INST);
  /* USER CODE END UART3_IRQn 0 */
  switch (DL_UART_Main_getPendingInterrupt(UART3_INST))
  {
  case DL_UART_IIDX_RX:
    /* USER CODE BEGIN UART3_RX */
    /* 读 FIFO 示例：
    while (!DL_UART_Main_isRXFIFOEmpty(UART3_INST))
    {
        uint8_t data = DL_UART_Main_receiveData(UART3_INST);
    }
    */
    /* USER CODE END UART3_RX */
    break;
  case DL_UART_IIDX_RX_TIMEOUT_ERROR:
    /* USER CODE BEGIN UART3_RX_TIMEOUT */
    /* USER CODE END UART3_RX_TIMEOUT */
    break;
  default:
    break;
  }
  /* USER CODE BEGIN UART3_IRQn 1 */

  /* USER CODE END UART3_IRQn 1 */
}

/**
 * @brief UART_COMM（UART2）中断（RX / RX_TIMEOUT_ERROR）
 */
void UART2_IRQHandler(void)
{
  /* USER CODE BEGIN UART2_IRQn 0 */
  Drv_Uart_HandleInterrupt(UART_COMM_INST);
  /* USER CODE END UART2_IRQn 0 */
  switch (DL_UART_Main_getPendingInterrupt(UART_COMM_INST))
  {
  case DL_UART_IIDX_RX:
    /* USER CODE BEGIN UART2_RX */
    /* 读 FIFO 示例：
    while (!DL_UART_Main_isRXFIFOEmpty(UART_COMM_INST))
    {
        uint8_t data = DL_UART_Main_receiveData(UART_COMM_INST);
    }
    */
    /* USER CODE END UART2_RX */
    break;
  case DL_UART_IIDX_RX_TIMEOUT_ERROR:
    /* USER CODE BEGIN UART2_RX_TIMEOUT */
    /* USER CODE END UART2_RX_TIMEOUT */
    break;
  default:
    break;
  }
  /* USER CODE BEGIN UART2_IRQn 1 */

  /* USER CODE END UART2_IRQn 1 */
}

/**
 * @brief UART_BLE（UART1）中断（DMA_DONE_RX / DMA_DONE_TX / RX_TIMEOUT_ERROR）
 */
void UART1_IRQHandler(void)
{
  /* USER CODE BEGIN UART1_IRQn 0 */
  Drv_Uart_HandleInterrupt(UART_BLE_INST);
  /* USER CODE END UART1_IRQn 0 */
  switch (DL_UART_Main_getPendingInterrupt(UART_BLE_INST))
  {
  case DL_UART_IIDX_DMA_DONE_RX:
    /* USER CODE BEGIN UART1_DMA_DONE_RX */
    /* USER CODE END UART1_DMA_DONE_RX */
    break;
  case DL_UART_IIDX_DMA_DONE_TX:
    /* USER CODE BEGIN UART1_DMA_DONE_TX */
    /* USER CODE END UART1_DMA_DONE_TX */
    break;
  case DL_UART_IIDX_RX_TIMEOUT_ERROR:
    /* USER CODE BEGIN UART1_RX_TIMEOUT */
    /* USER CODE END UART1_RX_TIMEOUT */
    break;
  default:
    break;
  }
  /* USER CODE BEGIN UART1_IRQn 1 */

  /* USER CODE END UART1_IRQn 1 */
}

/**
 * @brief DMA 中断（仅 CH0 开启：UART_BLE RX 单字节搬运）
 */
void DMA_IRQHandler(void)
{
  /* USER CODE BEGIN DMA_IRQn 0 */

  /* USER CODE END DMA_IRQn 0 */
  switch (DL_DMA_getPendingInterrupt(DMA))
  {
  case DL_DMA_EVENT_IIDX_DMACH0:
    /* USER CODE BEGIN DMA_CH0 */
    /* USER CODE END DMA_CH0 */
    break;
  default:
    break;
  }
  /* USER CODE BEGIN DMA_IRQn 1 */

  /* USER CODE END DMA_IRQn 1 */
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
