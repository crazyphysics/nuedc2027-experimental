/**
 * @file    bsp.cpp
 * @author  lyh
 * @date    2026-11-28
 * @brief   所有对外声明的全局对象统一定义在此文件
 */
#include "bsp.h"

#include "ti_msp_dl_config.h"
#include "drv_exti.h"
#include "drv_systick.h"

/**
 * LED: GPIO 输出, 低电平点亮
 *
 * LED_COMM   = PB21
 * LED_BLE    = PA4
 * LED_PWR_1  = PB9
 * LED_PWR_2  = PB10
 * LED_PWR_3  = PB11
 *
 * 引脚方向和初始电平由 SysConfig 配好, Led::Init() 只保证上电熄灭。
 */
drv::Led led_comm(GPIO_LEDS_LED_COMM_PORT, GPIO_LEDS_LED_COMM_PIN,
                  drv::Led::LightLevel::Low);
drv::Led led_ble(GPIO_LEDS_LED_BLE_PORT, GPIO_LEDS_LED_BLE_PIN,
                 drv::Led::LightLevel::Low);
drv::Led led_pwr_1(GPIO_LEDS_LED_PWR_1_PORT, GPIO_LEDS_LED_PWR_1_PIN,
                   drv::Led::LightLevel::Low);
drv::Led led_pwr_2(GPIO_LEDS_LED_PWR_2_PORT, GPIO_LEDS_LED_PWR_2_PIN,
                   drv::Led::LightLevel::Low);
drv::Led led_pwr_3(GPIO_LEDS_LED_PWR_3_PORT, GPIO_LEDS_LED_PWR_3_PIN,
                   drv::Led::LightLevel::Low);

/**
 * 按键: PA17, 内部上拉, 按下接地 -> 低电平有效
 * 由 BspTimerIrq() 每 1 ms 调用 TimerPollingCallback() 消抖。
 */
drv::Key key1(GPIO_KEY_PORT, GPIO_KEY_KEY1_PIN, drv::Key::TrigLevel::Low);

/**
 * 无源蜂鸣器: PA3, TIMG7_CH0
 *
 * TIMG7 计数时钟在 SysConfig 中配为 1 MHz:
 *      BUSCLK 80 MHz / 8 (divideRatio) / 10 (prescale) = 1 MHz
 * 驱动默认 DRV_BUSCLK_HZ = CPUCLK_FREQ = 80 MHz, 与硬件一致, 无需再设置。
 * 占空比固定 50%, 用 SetFrequency() 配置发声频率。
 */
drv::BuzzerPassive buzzer(PWM_BUZZER_INST, GPIO_PWM_BUZZER_C0_IDX);

/**
 * UART3: PB12/PB13, 115200 8N1
 */
drv::Uart uart3(UART3_INST);

/**
 * UART_COMM: PA21/PA22, 115200 8N1
 */
drv::Uart uart_comm(UART_COMM_INST);

/**
 * UART_BLE: PB6/PB7, 115200 8N1, 中断收发
 */
drv::Uart uart_ble(UART_BLE_INST);

/**
 * SPI_IMU: PB14(MISO)/PB15(MOSI)/PB16(SCLK), 8 MHz, 4 线 Mode 0
 *
 * 片选 PA12 在 SysConfig 中配成普通 GPIO 推挽输出, 由 drv::Spi 管理;
 * 传输函数自动拉低/释放, 一笔事务期间保持有效。
 */
drv::Spi spi(SPI_IMU_INST, GPIO_IMU_PORT, GPIO_IMU_CS_PIN);

/**
 * ICM-42670-P: 阻塞 SPI 读写, 片选由 drv::Spi 管理
 */
dev::ICM42670 imu(spi);

/**
 * AT8236 双路电机 (IN1/IN2 直接作为 PWM 输入, 慢衰减)
 *
 * motor_a: AIN1 = PA16 (TIMA1 C1, 飞线),  AIN2 = PA28 (TIMA1 C0)
 * motor_b: BIN1 = PB24 (TIMG12 C1),       BIN2 = PA23 (TIMG8 C0)
 *
 * 新板电机驱动板无 STBY, PB0/PB1 未接驱动芯片。
 */
dev::At8236 motor_a(PWM_MOTOR_INST, GPIO_PWM_MOTOR_C1_IDX,
                    PWM_MOTOR_INST, GPIO_PWM_MOTOR_C0_IDX);
dev::At8236 motor_b(PWM_MOTOR_B1_INST, GPIO_PWM_MOTOR_B1_C1_IDX,
                    PWM_MOTOR_B2_INST, GPIO_PWM_MOTOR_B2_C0_IDX);

/**
 * I2C EEPROM: PA10(SDA)/PA11(SCL), 400 kHz
 */
drv::I2c i2c_eeprom(I2C_EEPROM_INST);
dev::Eeprom eeprom(i2c_eeprom);

/**
 * 正交编码器
 *
 * encoder_e1: E1A = PA2,  E1B = PA31
 * encoder_e2: E2A = PA30, E2B = PA29
 */
dev::QuadratureDecoder encoder_e1;
dev::QuadratureDecoder encoder_e2;

namespace
{

// 四个 QEI 引脚的中断登记; 具体分发由 GROUP1_IRQHandler 里的
// Drv_Exti_HandlePending() 完成
drv::Exti exti_e1a(GPIO_QEI_PORT, GPIO_QEI_E1A_PIN);
drv::Exti exti_e1b(GPIO_QEI_PORT, GPIO_QEI_E1B_PIN);
drv::Exti exti_e2a(GPIO_QEI_PORT, GPIO_QEI_E2A_PIN);
drv::Exti exti_e2b(GPIO_QEI_PORT, GPIO_QEI_E2B_PIN);

// 任一边沿都读一次 A/B 两相, 把状态交给解码器
// 一次读取整个端口 DIN31_0, 保证 A/B 为同一时刻采样, 避免两次读之间边沿到来造成非法跳变
void OnEncoderE1(uint32_t)
{
    const uint32_t din = GPIO_QEI_PORT->DIN31_0;

    encoder_e1.Update((din & GPIO_QEI_E1A_PIN) != 0u,
                      (din & GPIO_QEI_E1B_PIN) != 0u);
}

void OnEncoderE2(uint32_t)
{
    const uint32_t din = GPIO_QEI_PORT->DIN31_0;

    encoder_e2.Update((din & GPIO_QEI_E2A_PIN) != 0u,
                      (din & GPIO_QEI_E2B_PIN) != 0u);
}

} // namespace

/**
 * @brief 1 ms 定时回调, 由 TIMG0 的 ZERO 中断驱动
 */
static void (*timer_1ms_callback)() = nullptr;

/**
 * @brief 板级初始化
 */
void BspInit()
{
    // SysTick 自由运行计数器, 提供微秒/毫秒时基
    SysTick_Init();

    // LED 上电全部熄灭
    led_comm.Init();
    led_ble.Init();
    led_pwr_1.Init();
    led_pwr_2.Init();
    led_pwr_3.Init();

    // KEY1: 1 ms 节拍, 10 次消抖
    key1.Init(10);

    buzzer.Init();

    // SPI 阻塞模式, 无 DMA
    spi.Init();

    // I2C EEPROM 阻塞轮询 + 总 MAGIC 自检
    i2c_eeprom.Init();
    eeprom.CheckMagic();

    // UART3 / UART_COMM 使用中断收发; 实际开启接收由应用调用 SetRxModeXxx()
    uart3.Init(drv::Uart::Mode::Interrupt, drv::Uart::Mode::Interrupt);
    uart_comm.Init(drv::Uart::Mode::Interrupt, drv::Uart::Mode::Interrupt);

    // UART_BLE 使用中断收发 (蓝牙控制帧)
    uart_ble.Init(drv::Uart::Mode::Interrupt, drv::Uart::Mode::Interrupt);

    // 编码器: 先记录初始电平(一次读端口 DIN), 再注册中断回调
    const uint32_t qei_din = GPIO_QEI_PORT->DIN31_0;

    encoder_e1.Init((qei_din & GPIO_QEI_E1A_PIN) != 0u,
                    (qei_din & GPIO_QEI_E1B_PIN) != 0u,
                    dev::QuadratureDecoder::PositiveDirection::kALeading);
    encoder_e2.Init((qei_din & GPIO_QEI_E2A_PIN) != 0u,
                    (qei_din & GPIO_QEI_E2B_PIN) != 0u,
                    dev::QuadratureDecoder::PositiveDirection::kALeading);

    exti_e1a.RegisterCallback(OnEncoderE1);
    exti_e1b.RegisterCallback(OnEncoderE1);
    exti_e2a.RegisterCallback(OnEncoderE2);
    exti_e2b.RegisterCallback(OnEncoderE2);

    motor_a.Init();
    motor_b.Init();
}

void TimRegister1msCallback(void (*callback)())
{
    timer_1ms_callback = callback;
}

extern "C" void BspTimerIrq(void)
{
    // KEY1 消抖轮询, 每 1 ms 一次
    key1.TimerPollingCallback();

    if (timer_1ms_callback != nullptr)
    {
        timer_1ms_callback();
    }
}
