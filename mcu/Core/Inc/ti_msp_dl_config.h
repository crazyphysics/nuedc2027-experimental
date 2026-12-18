/*
 * Copyright (c) 2023, Texas Instruments Incorporated - http://www.ti.com
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * *  Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 * *  Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * *  Neither the name of Texas Instruments Incorporated nor the names of
 *    its contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
 * OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 * OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

/*
 *  ============ ti_msp_dl_config.h =============
 *  Configured MSPM0 DriverLib module declarations
 *
 *  DO NOT EDIT - This file is generated for the MSPM0G350X
 *  by the SysConfig tool.
 */
#ifndef ti_msp_dl_config_h
#define ti_msp_dl_config_h

#define CONFIG_MSPM0G350X
#define CONFIG_MSPM0G3507

#if defined(__ti_version__) || defined(__TI_COMPILER_VERSION__)
#define SYSCONFIG_WEAK __attribute__((weak))
#elif defined(__IAR_SYSTEMS_ICC__)
#define SYSCONFIG_WEAK __weak
#elif defined(__GNUC__)
#define SYSCONFIG_WEAK __attribute__((weak))
#endif

#include <ti/devices/msp/msp.h>
#include <ti/driverlib/driverlib.h>
#include <ti/driverlib/m0p/dl_core.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 *  ======== SYSCFG_DL_init ========
 *  Perform all required MSP DL initialization
 *
 *  This function should be called once at a point before any use of
 *  MSP DL.
 */


/* clang-format off */

#define POWER_STARTUP_DELAY                                                (16)



#define CPUCLK_FREQ                                                     80000000
/* Defines for SYSPLL_ERR_01 Workaround */
/* Represent 1.000 as 1000 */
#define FLOAT_TO_INT_SCALE                                               (1000U)
#define FCC_EXPECTED_RATIO                                                  2500
#define FCC_UPPER_BOUND                       (FCC_EXPECTED_RATIO * (1 + 0.003))
#define FCC_LOWER_BOUND                       (FCC_EXPECTED_RATIO * (1 - 0.003))

bool SYSCFG_DL_SYSCTL_SYSPLL_init(void);


/* Defines for PWM_MOTOR */
#define PWM_MOTOR_INST                                                     TIMA1
#define PWM_MOTOR_INST_IRQHandler                               TIMA1_IRQHandler
#define PWM_MOTOR_INST_INT_IRQN                                 (TIMA1_INT_IRQn)
#define PWM_MOTOR_INST_CLK_FREQ                                         10000000
/* GPIO defines for channel 0 */
#define GPIO_PWM_MOTOR_C0_PORT                                             GPIOA
#define GPIO_PWM_MOTOR_C0_PIN                                     DL_GPIO_PIN_28
#define GPIO_PWM_MOTOR_C0_IOMUX                                   (IOMUX_PINCM3)
#define GPIO_PWM_MOTOR_C0_IOMUX_FUNC                  IOMUX_PINCM3_PF_TIMA1_CCP0
#define GPIO_PWM_MOTOR_C0_IDX                                DL_TIMER_CC_0_INDEX
/* GPIO defines for channel 1 */
#define GPIO_PWM_MOTOR_C1_PORT                                             GPIOA
#define GPIO_PWM_MOTOR_C1_PIN                                     DL_GPIO_PIN_16
#define GPIO_PWM_MOTOR_C1_IOMUX                                  (IOMUX_PINCM38)
#define GPIO_PWM_MOTOR_C1_IOMUX_FUNC                 IOMUX_PINCM38_PF_TIMA1_CCP1
#define GPIO_PWM_MOTOR_C1_IDX                                DL_TIMER_CC_1_INDEX

/* Defines for PWM_BUZZER */
#define PWM_BUZZER_INST                                                    TIMG7
#define PWM_BUZZER_INST_IRQHandler                              TIMG7_IRQHandler
#define PWM_BUZZER_INST_INT_IRQN                                (TIMG7_INT_IRQn)
#define PWM_BUZZER_INST_CLK_FREQ                                         1000000
/* GPIO defines for channel 0 */
#define GPIO_PWM_BUZZER_C0_PORT                                            GPIOA
#define GPIO_PWM_BUZZER_C0_PIN                                     DL_GPIO_PIN_3
#define GPIO_PWM_BUZZER_C0_IOMUX                                  (IOMUX_PINCM8)
#define GPIO_PWM_BUZZER_C0_IOMUX_FUNC                 IOMUX_PINCM8_PF_TIMG7_CCP0
#define GPIO_PWM_BUZZER_C0_IDX                               DL_TIMER_CC_0_INDEX

/* Defines for PWM_MOTOR_B1 */
#define PWM_MOTOR_B1_INST                                                 TIMG12
#define PWM_MOTOR_B1_INST_IRQHandler                           TIMG12_IRQHandler
#define PWM_MOTOR_B1_INST_INT_IRQN                             (TIMG12_INT_IRQn)
#define PWM_MOTOR_B1_INST_CLK_FREQ                                      10000000
/* GPIO defines for channel 1 */
#define GPIO_PWM_MOTOR_B1_C1_PORT                                          GPIOB
#define GPIO_PWM_MOTOR_B1_C1_PIN                                  DL_GPIO_PIN_24
#define GPIO_PWM_MOTOR_B1_C1_IOMUX                               (IOMUX_PINCM52)
#define GPIO_PWM_MOTOR_B1_C1_IOMUX_FUNC             IOMUX_PINCM52_PF_TIMG12_CCP1
#define GPIO_PWM_MOTOR_B1_C1_IDX                             DL_TIMER_CC_1_INDEX

/* Defines for PWM_MOTOR_B2 */
#define PWM_MOTOR_B2_INST                                                  TIMG8
#define PWM_MOTOR_B2_INST_IRQHandler                            TIMG8_IRQHandler
#define PWM_MOTOR_B2_INST_INT_IRQN                              (TIMG8_INT_IRQn)
#define PWM_MOTOR_B2_INST_CLK_FREQ                                      10000000
/* GPIO defines for channel 0 */
#define GPIO_PWM_MOTOR_B2_C0_PORT                                          GPIOA
#define GPIO_PWM_MOTOR_B2_C0_PIN                                  DL_GPIO_PIN_23
#define GPIO_PWM_MOTOR_B2_C0_IOMUX                               (IOMUX_PINCM53)
#define GPIO_PWM_MOTOR_B2_C0_IOMUX_FUNC              IOMUX_PINCM53_PF_TIMG8_CCP0
#define GPIO_PWM_MOTOR_B2_C0_IDX                             DL_TIMER_CC_0_INDEX



/* Defines for TIMER_0 */
#define TIMER_0_INST                                                     (TIMG0)
#define TIMER_0_INST_IRQHandler                                 TIMG0_IRQHandler
#define TIMER_0_INST_INT_IRQN                                   (TIMG0_INT_IRQn)
#define TIMER_0_INST_LOAD_VALUE                                           (499U)




/* Defines for I2C_EEPROM */
#define I2C_EEPROM_INST                                                     I2C0
#define I2C_EEPROM_INST_IRQHandler                               I2C0_IRQHandler
#define I2C_EEPROM_INST_INT_IRQN                                   I2C0_INT_IRQn
#define I2C_EEPROM_BUS_SPEED_HZ                                           400000
#define GPIO_I2C_EEPROM_SDA_PORT                                           GPIOA
#define GPIO_I2C_EEPROM_SDA_PIN                                   DL_GPIO_PIN_10
#define GPIO_I2C_EEPROM_IOMUX_SDA                                (IOMUX_PINCM21)
#define GPIO_I2C_EEPROM_IOMUX_SDA_FUNC                 IOMUX_PINCM21_PF_I2C0_SDA
#define GPIO_I2C_EEPROM_SCL_PORT                                           GPIOA
#define GPIO_I2C_EEPROM_SCL_PIN                                   DL_GPIO_PIN_11
#define GPIO_I2C_EEPROM_IOMUX_SCL                                (IOMUX_PINCM22)
#define GPIO_I2C_EEPROM_IOMUX_SCL_FUNC                 IOMUX_PINCM22_PF_I2C0_SCL


/* Defines for UART3 */
#define UART3_INST                                                         UART3
#define UART3_INST_FREQUENCY                                            80000000
#define UART3_INST_IRQHandler                                   UART3_IRQHandler
#define UART3_INST_INT_IRQN                                       UART3_INT_IRQn
#define GPIO_UART3_RX_PORT                                                 GPIOB
#define GPIO_UART3_TX_PORT                                                 GPIOB
#define GPIO_UART3_RX_PIN                                         DL_GPIO_PIN_13
#define GPIO_UART3_TX_PIN                                         DL_GPIO_PIN_12
#define GPIO_UART3_IOMUX_RX                                      (IOMUX_PINCM30)
#define GPIO_UART3_IOMUX_TX                                      (IOMUX_PINCM29)
#define GPIO_UART3_IOMUX_RX_FUNC                       IOMUX_PINCM30_PF_UART3_RX
#define GPIO_UART3_IOMUX_TX_FUNC                       IOMUX_PINCM29_PF_UART3_TX
#define UART3_BAUD_RATE                                                 (115200)
#define UART3_IBRD_80_MHZ_115200_BAUD                                       (43)
#define UART3_FBRD_80_MHZ_115200_BAUD                                       (26)
/* Defines for UART_COMM */
#define UART_COMM_INST                                                     UART2
#define UART_COMM_INST_FREQUENCY                                        40000000
#define UART_COMM_INST_IRQHandler                               UART2_IRQHandler
#define UART_COMM_INST_INT_IRQN                                   UART2_INT_IRQn
#define GPIO_UART_COMM_RX_PORT                                             GPIOA
#define GPIO_UART_COMM_TX_PORT                                             GPIOA
#define GPIO_UART_COMM_RX_PIN                                     DL_GPIO_PIN_22
#define GPIO_UART_COMM_TX_PIN                                     DL_GPIO_PIN_21
#define GPIO_UART_COMM_IOMUX_RX                                  (IOMUX_PINCM47)
#define GPIO_UART_COMM_IOMUX_TX                                  (IOMUX_PINCM46)
#define GPIO_UART_COMM_IOMUX_RX_FUNC                   IOMUX_PINCM47_PF_UART2_RX
#define GPIO_UART_COMM_IOMUX_TX_FUNC                   IOMUX_PINCM46_PF_UART2_TX
#define UART_COMM_BAUD_RATE                                             (115200)
#define UART_COMM_IBRD_40_MHZ_115200_BAUD                                   (21)
#define UART_COMM_FBRD_40_MHZ_115200_BAUD                                   (45)
/* Defines for UART_BLE */
#define UART_BLE_INST                                                      UART1
#define UART_BLE_INST_FREQUENCY                                         40000000
#define UART_BLE_INST_IRQHandler                                UART1_IRQHandler
#define UART_BLE_INST_INT_IRQN                                    UART1_INT_IRQn
#define GPIO_UART_BLE_RX_PORT                                              GPIOB
#define GPIO_UART_BLE_TX_PORT                                              GPIOB
#define GPIO_UART_BLE_RX_PIN                                       DL_GPIO_PIN_7
#define GPIO_UART_BLE_TX_PIN                                       DL_GPIO_PIN_6
#define GPIO_UART_BLE_IOMUX_RX                                   (IOMUX_PINCM24)
#define GPIO_UART_BLE_IOMUX_TX                                   (IOMUX_PINCM23)
#define GPIO_UART_BLE_IOMUX_RX_FUNC                    IOMUX_PINCM24_PF_UART1_RX
#define GPIO_UART_BLE_IOMUX_TX_FUNC                    IOMUX_PINCM23_PF_UART1_TX
#define UART_BLE_BAUD_RATE                                              (420000)
#define UART_BLE_IBRD_40_MHZ_420000_BAUD                                     (5)
#define UART_BLE_FBRD_40_MHZ_420000_BAUD                                    (61)




/* Defines for SPI_IMU */
#define SPI_IMU_INST                                                       SPI1
#define SPI_IMU_INST_IRQHandler                                 SPI1_IRQHandler
#define SPI_IMU_INST_INT_IRQN                                     SPI1_INT_IRQn
#define GPIO_SPI_IMU_PICO_PORT                                            GPIOB
#define GPIO_SPI_IMU_PICO_PIN                                    DL_GPIO_PIN_15
#define GPIO_SPI_IMU_IOMUX_PICO                                 (IOMUX_PINCM32)
#define GPIO_SPI_IMU_IOMUX_PICO_FUNC                 IOMUX_PINCM32_PF_SPI1_PICO
#define GPIO_SPI_IMU_POCI_PORT                                            GPIOB
#define GPIO_SPI_IMU_POCI_PIN                                    DL_GPIO_PIN_14
#define GPIO_SPI_IMU_IOMUX_POCI                                 (IOMUX_PINCM31)
#define GPIO_SPI_IMU_IOMUX_POCI_FUNC                 IOMUX_PINCM31_PF_SPI1_POCI
/* GPIO configuration for SPI_IMU */
#define GPIO_SPI_IMU_SCLK_PORT                                            GPIOB
#define GPIO_SPI_IMU_SCLK_PIN                                    DL_GPIO_PIN_16
#define GPIO_SPI_IMU_IOMUX_SCLK                                 (IOMUX_PINCM33)
#define GPIO_SPI_IMU_IOMUX_SCLK_FUNC                 IOMUX_PINCM33_PF_SPI1_SCLK
#define GPIO_SPI_IMU_CS0_PORT                                             GPIOB
#define GPIO_SPI_IMU_CS0_PIN                                     DL_GPIO_PIN_20
#define GPIO_SPI_IMU_IOMUX_CS0                                  (IOMUX_PINCM48)
#define GPIO_SPI_IMU_IOMUX_CS0_FUNC                   IOMUX_PINCM48_PF_SPI1_CS0



/* Defines for ADC_PWR */
#define ADC_PWR_INST                                                        ADC0
#define ADC_PWR_INST_IRQHandler                                  ADC0_IRQHandler
#define ADC_PWR_INST_INT_IRQN                                    (ADC0_INT_IRQn)
#define ADC_PWR_ADCMEM_0                                      DL_ADC12_MEM_IDX_0
#define ADC_PWR_ADCMEM_0_REF                     DL_ADC12_REFERENCE_VOLTAGE_VDDA
#define ADC_PWR_ADCMEM_0_REF_VOLTAGE_V                                       3.3
#define GPIO_ADC_PWR_C0_PORT                                               GPIOA
#define GPIO_ADC_PWR_C0_PIN                                       DL_GPIO_PIN_27
#define GPIO_ADC_PWR_IOMUX_C0                                    (IOMUX_PINCM60)
#define GPIO_ADC_PWR_IOMUX_C0_FUNC                (IOMUX_PINCM60_PF_UNCONNECTED)



/* Defines for DMA_CH2 */
#define DMA_CH2_CHAN_ID                                                      (2)
#define UART3_INST_DMA_TRIGGER_0                             (DMA_UART3_RX_TRIG)
/* Defines for DMA_CH3 */
#define DMA_CH3_CHAN_ID                                                      (3)
#define UART3_INST_DMA_TRIGGER_1                             (DMA_UART3_TX_TRIG)
/* Defines for DMA_CH0 */
#define DMA_CH0_CHAN_ID                                                      (0)
#define UART_BLE_INST_DMA_TRIGGER_0                          (DMA_UART1_RX_TRIG)
/* Defines for DMA_CH1 */
#define DMA_CH1_CHAN_ID                                                      (1)
#define UART_BLE_INST_DMA_TRIGGER_1                          (DMA_UART1_TX_TRIG)


/* Port definition for Pin Group GPIO_KEY */
#define GPIO_KEY_PORT                                                    (GPIOA)

/* Defines for KEY1: GPIOA.17 with pinCMx 39 on package pin 10 */
#define GPIO_KEY_KEY1_PIN                                       (DL_GPIO_PIN_17)
#define GPIO_KEY_KEY1_IOMUX                                      (IOMUX_PINCM39)
/* Port definition for Pin Group GPIO_GRP_2 */
#define GPIO_GRP_2_PORT                                                  (GPIOA)

/* Defines for PIN_2: GPIOA.18 with pinCMx 40 on package pin 11 */
#define GPIO_GRP_2_PIN_2_PIN                                    (DL_GPIO_PIN_18)
#define GPIO_GRP_2_PIN_2_IOMUX                                   (IOMUX_PINCM40)
/* Defines for LED_COMM: GPIOB.21 with pinCMx 49 on package pin 20 */
#define GPIO_LEDS_LED_COMM_PORT                                          (GPIOB)
#define GPIO_LEDS_LED_COMM_PIN                                  (DL_GPIO_PIN_21)
#define GPIO_LEDS_LED_COMM_IOMUX                                 (IOMUX_PINCM49)
/* Defines for LED_BLE: GPIOA.4 with pinCMx 9 on package pin 44 */
#define GPIO_LEDS_LED_BLE_PORT                                           (GPIOA)
#define GPIO_LEDS_LED_BLE_PIN                                    (DL_GPIO_PIN_4)
#define GPIO_LEDS_LED_BLE_IOMUX                                   (IOMUX_PINCM9)
/* Defines for LED_PWR_1: GPIOB.9 with pinCMx 26 on package pin 61 */
#define GPIO_LEDS_LED_PWR_1_PORT                                         (GPIOB)
#define GPIO_LEDS_LED_PWR_1_PIN                                  (DL_GPIO_PIN_9)
#define GPIO_LEDS_LED_PWR_1_IOMUX                                (IOMUX_PINCM26)
/* Defines for LED_PWR_2: GPIOB.10 with pinCMx 27 on package pin 62 */
#define GPIO_LEDS_LED_PWR_2_PORT                                         (GPIOB)
#define GPIO_LEDS_LED_PWR_2_PIN                                 (DL_GPIO_PIN_10)
#define GPIO_LEDS_LED_PWR_2_IOMUX                                (IOMUX_PINCM27)
/* Defines for LED_PWR_3: GPIOB.11 with pinCMx 28 on package pin 63 */
#define GPIO_LEDS_LED_PWR_3_PORT                                         (GPIOB)
#define GPIO_LEDS_LED_PWR_3_PIN                                 (DL_GPIO_PIN_11)
#define GPIO_LEDS_LED_PWR_3_IOMUX                                (IOMUX_PINCM28)
/* Port definition for Pin Group GPIO_QEI */
#define GPIO_QEI_PORT                                                    (GPIOA)

/* Defines for E1A: GPIOA.2 with pinCMx 7 on package pin 42 */
// pins affected by this interrupt request:["E1A","E1B","E2A","E2B"]
#define GPIO_QEI_INT_IRQN                                       (GPIOA_INT_IRQn)
#define GPIO_QEI_INT_IIDX                       (DL_INTERRUPT_GROUP1_IIDX_GPIOA)
#define GPIO_QEI_E1A_IIDX                                    (DL_GPIO_IIDX_DIO2)
#define GPIO_QEI_E1A_PIN                                         (DL_GPIO_PIN_2)
#define GPIO_QEI_E1A_IOMUX                                        (IOMUX_PINCM7)
/* Defines for E1B: GPIOA.31 with pinCMx 6 on package pin 39 */
#define GPIO_QEI_E1B_IIDX                                   (DL_GPIO_IIDX_DIO31)
#define GPIO_QEI_E1B_PIN                                        (DL_GPIO_PIN_31)
#define GPIO_QEI_E1B_IOMUX                                        (IOMUX_PINCM6)
/* Defines for E2A: GPIOA.30 with pinCMx 5 on package pin 37 */
#define GPIO_QEI_E2A_IIDX                                   (DL_GPIO_IIDX_DIO30)
#define GPIO_QEI_E2A_PIN                                        (DL_GPIO_PIN_30)
#define GPIO_QEI_E2A_IOMUX                                        (IOMUX_PINCM5)
/* Defines for E2B: GPIOA.29 with pinCMx 4 on package pin 36 */
#define GPIO_QEI_E2B_IIDX                                   (DL_GPIO_IIDX_DIO29)
#define GPIO_QEI_E2B_PIN                                        (DL_GPIO_PIN_29)
#define GPIO_QEI_E2B_IOMUX                                        (IOMUX_PINCM4)
/* Port definition for Pin Group GPIO_IMU */
#define GPIO_IMU_PORT                                                    (GPIOA)

/* Defines for FSYNC: GPIOA.15 with pinCMx 37 on package pin 8 */
#define GPIO_IMU_FSYNC_PIN                                      (DL_GPIO_PIN_15)
#define GPIO_IMU_FSYNC_IOMUX                                     (IOMUX_PINCM37)
/* Defines for INT1: GPIOA.14 with pinCMx 36 on package pin 7 */
#define GPIO_IMU_INT1_PIN                                       (DL_GPIO_PIN_14)
#define GPIO_IMU_INT1_IOMUX                                      (IOMUX_PINCM36)
/* Defines for INT2: GPIOA.13 with pinCMx 35 on package pin 6 */
#define GPIO_IMU_INT2_PIN                                       (DL_GPIO_PIN_13)
#define GPIO_IMU_INT2_IOMUX                                      (IOMUX_PINCM35)
/* Defines for CS: GPIOA.12 with pinCMx 34 on package pin 5 */
#define GPIO_IMU_CS_PIN                                         (DL_GPIO_PIN_12)
#define GPIO_IMU_CS_IOMUX                                        (IOMUX_PINCM34)
/* Defines for TRACK1: GPIOA.24 with pinCMx 54 on package pin 25 */
#define GPIO_TRACK_TRACK1_PORT                                           (GPIOA)
#define GPIO_TRACK_TRACK1_PIN                                   (DL_GPIO_PIN_24)
#define GPIO_TRACK_TRACK1_IOMUX                                  (IOMUX_PINCM54)
/* Defines for TRACK2: GPIOA.25 with pinCMx 55 on package pin 26 */
#define GPIO_TRACK_TRACK2_PORT                                           (GPIOA)
#define GPIO_TRACK_TRACK2_PIN                                   (DL_GPIO_PIN_25)
#define GPIO_TRACK_TRACK2_IOMUX                                  (IOMUX_PINCM55)
/* Defines for TRACK3: GPIOA.26 with pinCMx 59 on package pin 30 */
#define GPIO_TRACK_TRACK3_PORT                                           (GPIOA)
#define GPIO_TRACK_TRACK3_PIN                                   (DL_GPIO_PIN_26)
#define GPIO_TRACK_TRACK3_IOMUX                                  (IOMUX_PINCM59)
/* Defines for TRACK4: GPIOB.27 with pinCMx 58 on package pin 29 */
#define GPIO_TRACK_TRACK4_PORT                                           (GPIOB)
#define GPIO_TRACK_TRACK4_PIN                                   (DL_GPIO_PIN_27)
#define GPIO_TRACK_TRACK4_IOMUX                                  (IOMUX_PINCM58)
/* Defines for TRACK5: GPIOB.26 with pinCMx 57 on package pin 28 */
#define GPIO_TRACK_TRACK5_PORT                                           (GPIOB)
#define GPIO_TRACK_TRACK5_PIN                                   (DL_GPIO_PIN_26)
#define GPIO_TRACK_TRACK5_IOMUX                                  (IOMUX_PINCM57)
/* Defines for TRACK6: GPIOB.25 with pinCMx 56 on package pin 27 */
#define GPIO_TRACK_TRACK6_PORT                                           (GPIOB)
#define GPIO_TRACK_TRACK6_PIN                                   (DL_GPIO_PIN_25)
#define GPIO_TRACK_TRACK6_IOMUX                                  (IOMUX_PINCM56)
/* Defines for PA0: GPIOA.0 with pinCMx 1 on package pin 33 */
#define GPIO_RESERVED_PA0_PORT                                           (GPIOA)
#define GPIO_RESERVED_PA0_PIN                                    (DL_GPIO_PIN_0)
#define GPIO_RESERVED_PA0_IOMUX                                   (IOMUX_PINCM1)
/* Defines for PA8: GPIOA.8 with pinCMx 19 on package pin 54 */
#define GPIO_RESERVED_PA8_PORT                                           (GPIOA)
#define GPIO_RESERVED_PA8_PIN                                    (DL_GPIO_PIN_8)
#define GPIO_RESERVED_PA8_IOMUX                                  (IOMUX_PINCM19)
/* Defines for PA9: GPIOA.9 with pinCMx 20 on package pin 55 */
#define GPIO_RESERVED_PA9_PORT                                           (GPIOA)
#define GPIO_RESERVED_PA9_PIN                                    (DL_GPIO_PIN_9)
#define GPIO_RESERVED_PA9_IOMUX                                  (IOMUX_PINCM20)
/* Defines for PA1: GPIOA.1 with pinCMx 2 on package pin 34 */
#define GPIO_RESERVED_PA1_PORT                                           (GPIOA)
#define GPIO_RESERVED_PA1_PIN                                    (DL_GPIO_PIN_1)
#define GPIO_RESERVED_PA1_IOMUX                                   (IOMUX_PINCM2)
/* Defines for PB19: GPIOB.19 with pinCMx 45 on package pin 16 */
#define GPIO_RESERVED_PB19_PORT                                          (GPIOB)
#define GPIO_RESERVED_PB19_PIN                                  (DL_GPIO_PIN_19)
#define GPIO_RESERVED_PB19_IOMUX                                 (IOMUX_PINCM45)




/* clang-format on */

void SYSCFG_DL_init(void);
void SYSCFG_DL_initPower(void);
void SYSCFG_DL_GPIO_init(void);
void SYSCFG_DL_SYSCTL_init(void);

bool SYSCFG_DL_SYSCTL_SYSPLL_init(void);
void SYSCFG_DL_PWM_MOTOR_init(void);
void SYSCFG_DL_PWM_BUZZER_init(void);
void SYSCFG_DL_PWM_MOTOR_B1_init(void);
void SYSCFG_DL_PWM_MOTOR_B2_init(void);
void SYSCFG_DL_TIMER_0_init(void);
void SYSCFG_DL_I2C_EEPROM_init(void);
void SYSCFG_DL_UART3_init(void);
void SYSCFG_DL_UART_COMM_init(void);
void SYSCFG_DL_UART_BLE_init(void);
void SYSCFG_DL_SPI_IMU_init(void);
void SYSCFG_DL_ADC_PWR_init(void);
void SYSCFG_DL_DMA_init(void);



bool SYSCFG_DL_saveConfiguration(void);
bool SYSCFG_DL_restoreConfiguration(void);

#ifdef __cplusplus
}
#endif

#endif /* ti_msp_dl_config_h */
