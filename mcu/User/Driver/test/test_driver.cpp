/**
 * @file test_driver.cpp
 * @author lyh
 * @date 2026-11-20
 * @brief User/Driver 驱动层自检
 *
 * 由 TaskInit() 通过弱符号 DrvTestInit() 调用, 一次性跑完;
 * 结果写入 drv_test_* 全局数组, 用 J-Link 读内存查看。
 * 测试内容与判据见同目录 plan.md。
 *
 * 本文件只读驱动接口/寄存器, 不修改任何 drv_* 源文件。
 */
#include "ti_msp_dl_config.h"

#include "bsp.h"
#include "dev_midi.h"
#include "dev_music.h"
#include "drv_buzzer.h"
#include "drv_exti.h"
#include "drv_key.h"
#include "drv_led.h"
#include "drv_spi.h"
#include "drv_systick.h"
#include "drv_uart.h"

// ---------------------------------------------------------------------------
// 结果存储 (J-Link 直接读)
// ---------------------------------------------------------------------------
extern "C"
{
volatile uint32_t drv_test_done = 0;
volatile uint32_t drv_test_count = 0;
volatile uint32_t drv_test_fail = 0;
volatile int32_t drv_test_id[32] = {};
volatile int32_t drv_test_result[32] = {};   // 0=SKIP 1=PASS 2=FAIL
volatile int32_t drv_test_actual[32] = {};
volatile int32_t drv_test_expected[32] = {};
}

namespace
{

// ---------------------------- 结果记录 ------------------------------------

void Record(int32_t id, bool pass, int32_t actual, int32_t expected)
{
    const uint32_t index = drv_test_count;
    if (index >= (sizeof(drv_test_id) / sizeof(drv_test_id[0])))
    {
        return;
    }

    drv_test_id[index] = id;
    drv_test_result[index] = pass ? 1 : 2;
    drv_test_actual[index] = actual;
    drv_test_expected[index] = expected;
    drv_test_count = index + 1;

    if (!pass)
    {
        drv_test_fail++;
    }
}

uint32_t NowUs()
{
    return static_cast<uint32_t>(SysTick_GetCurrentTimeUs());
}

int32_t Abs32(int32_t v)
{
    return v < 0 ? -v : v;
}

// ---------------------------- UART 辅助 -----------------------------------

bool WaitUartIdle(UART_Regs *uart, uint32_t timeout_ms)
{
    const uint32_t start = static_cast<uint32_t>(SysTick_GetCurrentTimeMs());
    while (static_cast<uint32_t>(SysTick_GetCurrentTimeMs()) - start < timeout_ms)
    {
        if (DL_UART_isTXFIFOEmpty(uart) && !DL_UART_isBusy(uart))
        {
            return true;
        }
    }
    return false;
}

volatile uint32_t s_exti_count = 0;

void OnTestExti(uint32_t pin)
{
    (void)pin;
    s_exti_count++;
}

dev::Midi *s_tone_midi = nullptr;

void OnToneTick()
{
    if (s_tone_midi != nullptr)
    {
        s_tone_midi->Timer1msCalculateCallback();
    }
}

/**
 * @brief 用老版本 MIDI 驱动播放一段提示音, 人工听 PA3 蜂鸣器是否发声
 * @note  阻塞约 1 秒, 播放期间由 TIMG0 1 ms 中断推进状态机
 */
void PlayBuzzerToneTest()
{
    static dev::Midi midi(buzzer);
    midi.Init(150);
    midi.SetArticulationGapMs(10);

    s_tone_midi = &midi;
    TimRegister1msCallback(OnToneTick);
    midi.AddEvents(music::g_music_event_test, music::kMusicEventTestLength);

    while (midi.GetStatus() != dev::Midi::Status::kIdle || midi.GetQueueSize() > 0)
    {
        SysTick_DelayMs(10);
    }

    TimRegister1msCallback(nullptr);
    s_tone_midi = nullptr;
    midi.Stop();
}

} // namespace

// ---------------------------------------------------------------------------
// 测试入口
// ---------------------------------------------------------------------------
extern "C" void DrvTestInit(void)
{
    SysTick_Init();

    // ---------------------- 1. 时间戳单调递增 ------------------------------
    {
        const uint32_t t0 = NowUs();
        for (int i = 0; i < 100; ++i)
        {
            SysTick_DelayUs(10);
        }
        const int32_t dt = static_cast<int32_t>(NowUs() - t0);
        Record(1, Abs32(dt - 1000) <= 200, dt, 1000);
    }

    // ---------------------- 2. DelayUs 精度 --------------------------------
    {
        const uint32_t t0 = NowUs();
        SysTick_DelayUs(1000);
        const int32_t dt = static_cast<int32_t>(NowUs() - t0);
        Record(2, dt >= 900 && dt <= 1200, dt, 1000);
    }

    // ---------------------- 3. DelayMs 精度 --------------------------------
    {
        const uint32_t t0 = NowUs();
        SysTick_DelayMs(10);
        const int32_t dt = static_cast<int32_t>(NowUs() - t0);
        Record(3, dt >= 9000 && dt <= 11500, dt, 10000);
    }

    // ---------------------- 4. 软件定时器 ----------------------------------
    {
        SoftTimer_t timer;
        timer.start_time = NowUs();
        timer.expire_time = 1000;

        const bool early = Is_Timer_ExpiredUs(&timer, Expire_Once);
        SysTick_DelayUs(1200);
        const bool late = Is_Timer_ExpiredUs(&timer, Expire_Once);

        // 编码: 未到期却触发=10, 到期未触发=1, 正常=0... 期望只在到期后为 true
        const int32_t actual = (early ? 10 : 0) + (late ? 1 : 0);
        Record(4, !early && late, actual, 1);
    }

    // ---------------------- 5. GetDeltaT -----------------------------------
    {
        uint32_t last = SysTick->VAL & 0x00FFFFFFUL;
        SysTick_DelayUs(2000);
        const float dt = SysTick_GetDeltaT(&last);
        const int32_t us = static_cast<int32_t>(dt * 1.0e6f);
        Record(5, us >= 1800 && us <= 2200, us, 2000);
    }

    // ---------------------- 6. 与 TIMA0 1 kHz 互校 -------------------------
    {
        uint32_t prev = DL_Timer_getTimerCount(PWM_MOTOR_INST);
        uint32_t wraps = 0;
        const uint32_t start = NowUs();

        while (static_cast<int32_t>(NowUs() - start) < 100000)
        {
            const uint32_t curr = DL_Timer_getTimerCount(PWM_MOTOR_INST);
            if (curr > prev)
            {
                wraps++;    // 递减计数, 从 0 回绕到 LOAD
            }
            prev = curr;
        }

        Record(6, wraps >= 98 && wraps <= 102, static_cast<int32_t>(wraps), 100);
    }

    // ---------------------- 7/8. LED (GPIO) --------------------------------
    {
        drv::Led led(GPIO_LEDS_LED_COMM_PORT, GPIO_LEDS_LED_COMM_PIN,
                     drv::Led::LightLevel::Low);

        led.Init();
        const bool off_high = (GPIO_LEDS_LED_COMM_PORT->DOUT31_0 & GPIO_LEDS_LED_COMM_PIN) != 0;
        led.On();
        const bool on_low = (GPIO_LEDS_LED_COMM_PORT->DOUT31_0 & GPIO_LEDS_LED_COMM_PIN) == 0;
        const int32_t bright_on = static_cast<int32_t>(led.GetBrightnessPercent());
        led.Off();
        const bool off_high2 = (GPIO_LEDS_LED_COMM_PORT->DOUT31_0 & GPIO_LEDS_LED_COMM_PIN) != 0;
        const int32_t bright_off = static_cast<int32_t>(led.GetBrightnessPercent());

        const int32_t actual = (off_high ? 0 : 1) * 100 + (on_low ? 0 : 1) * 10 +
                               (off_high2 ? 0 : 1);
        Record(7, off_high && on_low && off_high2, actual, 0);

        const int32_t bright_actual = bright_on * 1000 + bright_off;
        Record(8, bright_on == 100 && bright_off == 0, bright_actual, 100000);
    }

    // ---------------------- 9. Key 状态机 ----------------------------------
    {
        // 临时打开该引脚的输入缓冲, 让输出电平可以被读回
        IOMUX->SECCFG.PINCM[GPIO_LEDS_LED_COMM_IOMUX] |= IOMUX_PINCM_INENA_ENABLE;

        DL_GPIO_clearPins(GPIO_LEDS_LED_COMM_PORT, GPIO_LEDS_LED_COMM_PIN);
        SysTick_DelayUs(50);

        drv::Key key(GPIO_LEDS_LED_COMM_PORT, GPIO_LEDS_LED_COMM_PIN,
                     drv::Key::TrigLevel::High);
        key.Init(3);
        const bool released_before = key.IsPressed();

        DL_GPIO_setPins(GPIO_LEDS_LED_COMM_PORT, GPIO_LEDS_LED_COMM_PIN);
        SysTick_DelayUs(50);
        for (int i = 0; i < 5; ++i)
        {
            key.TimerPollingCallback();
        }
        const bool pressed = key.IsPressed();

        DL_GPIO_clearPins(GPIO_LEDS_LED_COMM_PORT, GPIO_LEDS_LED_COMM_PIN);
        SysTick_DelayUs(50);
        for (int i = 0; i < 5; ++i)
        {
            key.TimerPollingCallback();
        }
        const bool released_after = key.IsPressed();

        const int32_t actual = ((!released_before) ? 4 : 0) + (pressed ? 2 : 0) +
                               ((!released_after) ? 1 : 0);
        Record(9, !released_before && pressed && !released_after, actual, 7);
    }

    // ---------------------- 10. Exti 硬件路径 ------------------------------
    {
        // 当前 pinout 下 GROUP1 ISR 只分发 GPIOA, 测试脚改用 LED_BLE(PA4, GPIOA);
        // QEI 四脚(PA2/PA31/PA30/PA29)也在 GPIOA, 重设极性时保留它们的双边沿配置;
        // 输出脚默认关闭输入缓冲, 打开后才能产生边沿中断
        IOMUX->SECCFG.PINCM[GPIO_LEDS_LED_BLE_IOMUX] |= IOMUX_PINCM_INENA_ENABLE;
        DL_GPIO_setLowerPinsPolarity(GPIOA,
                                     DL_GPIO_PIN_4_EDGE_RISE_FALL |
                                     DL_GPIO_PIN_2_EDGE_RISE_FALL);
        DL_GPIO_setUpperPinsPolarity(GPIOA,
                                     DL_GPIO_PIN_31_EDGE_RISE_FALL |
                                     DL_GPIO_PIN_30_EDGE_RISE_FALL |
                                     DL_GPIO_PIN_29_EDGE_RISE_FALL);

        // static: 实例会登记进驱动表, 生命周期必须覆盖整个程序
        static drv::Exti test_exti(GPIOA, GPIO_LEDS_LED_BLE_PIN);

        // 先把引脚拉回高电平并稳定, 再注册回调, 避免把这次切换也算成一个边沿
        DL_GPIO_setPins(GPIOA, GPIO_LEDS_LED_BLE_PIN);
        SysTick_DelayMs(2);

        s_exti_count = 0;
        test_exti.RegisterCallback(OnTestExti);

        DL_GPIO_clearPins(GPIOA, GPIO_LEDS_LED_BLE_PIN);   // 下降沿
        SysTick_DelayMs(2);
        DL_GPIO_setPins(GPIOA, GPIO_LEDS_LED_BLE_PIN);     // 上升沿
        SysTick_DelayMs(2);

        Record(10, s_exti_count == 2, static_cast<int32_t>(s_exti_count), 2);

        // 关闭该引脚中断, 避免影响后续测试
        test_exti.RegisterCallback(nullptr);
    }

    // ---------------------- 11. Exti 直接分发 ------------------------------
    {
        static drv::Exti direct_exti(GPIOA, GPIO_LEDS_LED_BLE_PIN);
        s_exti_count = 0;

        direct_exti.RegisterCallback(OnTestExti);
        drv::Exti::HandleIrq(GPIOA, GPIO_LEDS_LED_BLE_PIN);
        direct_exti.RegisterCallback(nullptr);

        Record(11, s_exti_count == 1, static_cast<int32_t>(s_exti_count), 1);
    }

    // ---------------------- 12/13. LED (PWM) -------------------------------
    {
        // 电机 PWM 已改为驱动 IN1/IN2 引脚, LED PWM 用例借用蜂鸣器 TIMG7
        drv::Led led_pwm(PWM_BUZZER_INST, GPIO_PWM_BUZZER_C0_IDX, drv::Led::LightLevel::Low);
        led_pwm.Init();

        const uint32_t load = DL_Timer_getLoadValue(PWM_BUZZER_INST);
        const uint32_t ccv_off =
            DL_Timer_getCaptureCompareValue(PWM_BUZZER_INST, GPIO_PWM_BUZZER_C0_IDX);
        led_pwm.On();
        const uint32_t ccv_on =
            DL_Timer_getCaptureCompareValue(PWM_BUZZER_INST, GPIO_PWM_BUZZER_C0_IDX);

        // 低电平点亮: 熄灭=输出恒高(比较值 0), 点亮=输出恒低(比较值 LOAD)
        // 蜂鸣器驱动在 BSP 初始化时已把 LOAD 改成 2 kHz 对应值, 这里按当前 LOAD 判断
        const bool pass12 = (ccv_off == 0U) && (ccv_on == load);
        const int32_t actual12 = static_cast<int32_t>(ccv_off) * 10000 +
                                 static_cast<int32_t>(ccv_on);
        const int32_t expect12 = static_cast<int32_t>(load);
        Record(12, pass12, actual12, expect12);

        led_pwm.SetBrightnessPercent(30.0f);
        const uint32_t ccv30 =
            DL_Timer_getCaptureCompareValue(PWM_BUZZER_INST, GPIO_PWM_BUZZER_C0_IDX);
        // 30% 亮度(低电平点亮): 高电平占比 70%, 与 drv::Led 的换算一致
        const int32_t expect_ccv30 = static_cast<int32_t>(
            (30.0f * static_cast<float>(load + 1u)) / 100.0f + 0.5f) - 1;
        const int32_t bright = static_cast<int32_t>(led_pwm.GetBrightnessPercent());
        Record(13, (static_cast<int32_t>(ccv30) == expect_ccv30) && Abs32(bright - 30) <= 1,
               static_cast<int32_t>(ccv30) * 1000 + bright, expect_ccv30 * 1000 + 30);

        led_pwm.Off();
    }

    // ---------------------- 14/15/16. 无源蜂鸣器 ---------------------------
    {
        drv::BuzzerPassive buzzer(PWM_BUZZER_INST, GPIO_PWM_BUZZER_C0_IDX);
        buzzer.Init();

        const uint32_t load = DL_Timer_getLoadValue(PWM_BUZZER_INST);
        Record(14, load == 499U, static_cast<int32_t>(load), 499);

        const uint32_t ccv_off =
            DL_Timer_getCaptureCompareValue(PWM_BUZZER_INST, GPIO_PWM_BUZZER_C0_IDX);
        buzzer.On();
        const uint32_t ccv_on =
            DL_Timer_getCaptureCompareValue(PWM_BUZZER_INST, GPIO_PWM_BUZZER_C0_IDX);
        Record(15, (ccv_off == load) && (ccv_on == 249U),
               static_cast<int32_t>(ccv_off) * 10000 + static_cast<int32_t>(ccv_on),
               499 * 10000 + 249);

        buzzer.SetFrequency(4000);
        const int32_t freq = static_cast<int32_t>(buzzer.GetFrequency());
        Record(16, freq >= 3960 && freq <= 4040, freq, 4000);

        buzzer.Off();
    }

    // ---------------------- 17. 有源蜂鸣器 --------------------------------
    // 新板取消了 STBY, 借用已配成输出的 IMU 片选脚做普通 GPIO 翻转测试
    {
        drv::BuzzerActive buzzer(GPIO_IMU_PORT, GPIO_IMU_CS_PIN,
                                 drv::BuzzerActive::Level::High);
        buzzer.Init();
        const bool off_low = (GPIO_IMU_PORT->DOUT31_0 & GPIO_IMU_CS_PIN) == 0;

        buzzer.On();
        const bool on_high = (GPIO_IMU_PORT->DOUT31_0 & GPIO_IMU_CS_PIN) != 0;
        const bool is_on = buzzer.IsOn();

        buzzer.Off();
        const bool off_low2 = (GPIO_IMU_PORT->DOUT31_0 & GPIO_IMU_CS_PIN) == 0;
        const bool is_off = !buzzer.IsOn();

        const int32_t actual = (off_low ? 0 : 1) * 1000 + (on_high ? 0 : 1) * 100 +
                               (is_on ? 0 : 1) * 10 + (off_low2 ? 0 : 1) * 1;
        Record(17, off_low && on_high && is_on && off_low2 && is_off, actual, 0);
    }

    // ---------------------- 18/19. UART 轮询/中断发送 ----------------------
    {
        static drv::Uart uart_comm(UART_COMM_INST);  // static: 实例表里的指针必须长期有效
        const uint8_t msg[4] = {'T', 'E', 'S', 'T'};

        uart_comm.Init(drv::Uart::Mode::Polling, drv::Uart::Mode::Polling);
        const uint8_t r1 = uart_comm.Transmit(msg, sizeof(msg));
        const bool idle = WaitUartIdle(UART_COMM_INST, 10);
        Record(18, r1 == drv::Uart::kOk && idle,
               static_cast<int32_t>(r1) * 10 + (idle ? 1 : 0), 1);

        uart_comm.Init(drv::Uart::Mode::Interrupt, drv::Uart::Mode::Polling);
        const uint8_t r2 = uart_comm.Transmit(msg, sizeof(msg));
        const bool idle2 = WaitUartIdle(UART_COMM_INST, 10);
        SysTick_DelayUs(200);
        // 上一帧应已完成, 此时再发不应返回 BUSY
        const uint8_t r3 = uart_comm.TransmitAdd(msg, sizeof(msg));

        const bool pass19 = (r2 == drv::Uart::kOk) && idle2 && (r3 == drv::Uart::kOk);
        Record(19, pass19, static_cast<int32_t>(r2) * 100 + static_cast<int32_t>(r3),
               drv::Uart::kOk);

        SysTick_DelayUs(500);
    }

    // ---------------------- 20/21. UART DMA (UART_BLE) ---------------------
    {
        static drv::Uart uart_ble(UART_BLE_INST);  // static: 实例表里的指针必须长期有效
        const uint8_t msg[4] = {'D', 'M', 'A', '!'};

        uart_ble.Init(drv::Uart::Mode::DMA, drv::Uart::Mode::Polling);
        uart_ble.SetDmaChannels(DMA_CH1_CHAN_ID, DMA_CH0_CHAN_ID);

        const uint8_t r = uart_ble.Transmit(msg, sizeof(msg));

        uint32_t start = static_cast<uint32_t>(SysTick_GetCurrentTimeMs());
        while (DL_DMA_isChannelEnabled(DMA, DMA_CH1_CHAN_ID) &&
               static_cast<uint32_t>(SysTick_GetCurrentTimeMs()) - start < 20)
        {
        }
        const bool finished = !DL_DMA_isChannelEnabled(DMA, DMA_CH1_CHAN_ID);

        Record(20, r == drv::Uart::kOk && finished,
               static_cast<int32_t>(r) * 10 + (finished ? 1 : 0), 1);

        // ------------------ 21. UART DMA 接收挂起/停止 ----------------------
        uart_ble.Init(drv::Uart::Mode::DMA, drv::Uart::Mode::DMA);
        const uint8_t r1 = uart_ble.SetRxModeDma();
        const bool armed = DL_DMA_isChannelEnabled(DMA, DMA_CH0_CHAN_ID);
        const uint8_t r2 = uart_ble.StopReceive();
        const bool stopped = !DL_DMA_isChannelEnabled(DMA, DMA_CH0_CHAN_ID);

        const int32_t actual = static_cast<int32_t>(r1) * 1000 +
                               static_cast<int32_t>(r2) * 100 + (armed ? 10 : 0) +
                               (stopped ? 1 : 0);
        Record(21, r1 == drv::Uart::kOk && r2 == drv::Uart::kOk && armed && stopped,
               actual, 11);
    }

    // ---------------------- 22/23. SPI 阻塞收发 ----------------------------
    {
        static drv::Spi spi(SPI_IMU_INST, nullptr, 0);  // static: 实例表里的指针必须长期有效
        spi.Init();

        const uint8_t tx4[4] = {0x01, 0x02, 0x03, 0x04};
        const drv::Spi::Status s22 = spi.Transmit(tx4, sizeof(tx4));
        Record(22, s22 == drv::Spi::Status::Ok, static_cast<int32_t>(s22), 0);

        const uint8_t tx8[8] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88};
        uint8_t rx8[8] = {};
        const drv::Spi::Status s23 = spi.TransmitReceive(tx8, rx8, sizeof(tx8));
        Record(23, s23 == drv::Spi::Status::Ok, static_cast<int32_t>(s23), 0);

        spi.Deselect();
    }

    // 人工听音项: 用老版本 MIDI 驱动给蜂鸣器 PA3 放一段提示音
    PlayBuzzerToneTest();

    drv_test_done = 1;
}

extern "C" void DrvTestLoop(void)
{
}
