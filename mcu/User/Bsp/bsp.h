/**
 * @file    bsp.h
 * @author  lyh
 * @date    2026-11-28
 * @brief   板级支持包, 本板所有外设对象的对外声明
 *
 * 本板外设 (详见 pinout.md):
 *      PB21          LED_COMM,      GPIO, 低电平点亮
 *      PA4           LED_BLE,       GPIO, 低电平点亮
 *      PB9/PB10/PB11 LED_PWR_1/2/3, GPIO, 低电平点亮
 *      PA17          KEY1,          按下接地
 *      PA3           无源蜂鸣器,    TIMG7_CH0
 *      PB12 / PB13   UART3,         TX/RX
 *      PA21 / PA22   UART_COMM,     TX/RX
 *      PB6  / PB7    UART_BLE,      TX/RX, 中断
 *      PB14/PB15/PB16/PA12  SPI_IMU, 4 线 MISO/MOSI/SCK/软件片选
 *      PA5  / PA6    8 MHz HFXT
 *      PB0  / PB1    电机 PWM,     TIMA1 C0/C1
 *      PA2 / PA31 / PA30 / PA29  QEI, E1A/E1B/E2A/E2B
 *
 * 说明: 电机与编码器由 BSP 创建并接好中断; 巡线暂无对应驱动类。
 */
#ifndef BSP_H
#define BSP_H

#include "drv_buzzer.h"
#include "drv_key.h"
#include "drv_led.h"
#include "drv_spi.h"
#include "drv_uart.h"
#include "drv_i2c.h"
#include "dev_icm42670.h"
#include "dev_motor.h"
#include "dev_qei.h"
#include "dev_eeprom.h"

/**
 * @brief 板级初始化, 初始化本文件里所有外设对象并启动 1 ms 节拍
 * @note  必须在 SYSCFG_DL_init() 之后调用, 在 TaskInit() 里调用即可
 */
void BspInit();

/**
 * @brief 注册 1 ms 定时回调, 由 TIMG0 更新中断驱动
 * @param callback 回调函数, 每 1 ms 执行一次
 */
void TimRegister1msCallback(void (*callback)());

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief TIMG0 1 ms 中断入口, 由 tsk_mspm0g350x_it.c 调用
 * @note  内部先轮询 KEY1 消抖, 再执行用户注册的回调
 */
void BspTimerIrq(void);

#ifdef __cplusplus
} // extern "C"
#endif

/**
 * LED: GPIO 输出, 低电平点亮
 */
extern drv::Led led_comm;   // PB21
extern drv::Led led_ble;    // PA4
extern drv::Led led_pwr_1;  // PB9
extern drv::Led led_pwr_2;  // PB10
extern drv::Led led_pwr_3;  // PB11

/**
 * 按键: PA17, 内部上拉, 按下接地
 */
extern drv::Key key1;

/**
 * 无源蜂鸣器: PA3, TIMG7_CH0, 占空比 50%, 频率由 SetFrequency() 配置
 */
extern drv::BuzzerPassive buzzer;

/**
 * UART3: PB12/PB13, 115200 8N1, 中断收发
 */
extern drv::Uart uart3;

/**
 * UART_COMM: PA21/PA22, 115200 8N1, 中断收发
 */
extern drv::Uart uart_comm;

/**
 * UART_BLE: PB6/PB7, 115200 8N1, 中断收发
 */
extern drv::Uart uart_ble;

/**
 * SPI_IMU: PB14/PB15/PB16, 8 MHz, 4 线 Mode 0, 片选 PA12 为普通 GPIO(由 drv::Spi 管理)
 * 阻塞收发, 不使用 DMA/中断
 */
extern drv::Spi spi;

/**
 * ICM-42670-P: SPI1 4 线 + GPIO 软件片选 PA12, 阻塞读写(无 DMA/中断)
 * INT1/INT2/FSYNC 暂不使用
 */
extern dev::ICM42670 imu;

// AT8236 双路电机: IN1/IN2 直接作为 PWM 输入(慢衰减)
// motor_a: AIN1 = PA16 (TIMA1 C1, 飞线),  AIN2 = PA28 (TIMA1 C0)
// motor_b: BIN1 = PB24 (TIMG12 C1),       BIN2 = PA23 (TIMG8 C0)
// 新板电机驱动板无 STBY
extern dev::At8236 motor_a;
extern dev::At8236 motor_b;

/**
 * I2C EEPROM: PA10(SDA)/PA11(SCL), 400 kHz, 内部上拉
 * eeprom 的前 32 字节保留, 应用数据从偏移 32 开始
 */
extern drv::I2c i2c_eeprom;
extern dev::Eeprom eeprom;

// 正交编码器, 由 Exti 回调更新计数
// encoder_e1: E1A = PA2,  E1B = PA31
// encoder_e2: E2A = PA30, E2B = PA29
// 速度换算由应用调用 GetSpeedRad() 完成, BSP 不跑速度环
extern dev::QuadratureDecoder encoder_e1;
extern dev::QuadratureDecoder encoder_e2;

#endif // BSP_H
