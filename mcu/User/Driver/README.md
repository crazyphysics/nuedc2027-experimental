# MSPM0G3507 外设驱动适配层

对齐 `~/Documents/stm32/MyBoard/User/Driver` 的 STM32 HAL 驱动封装，
类名与方法名保持一致，仅把 STM32 特有类型换成 TI DriverLib 等价物。
对外行为（On/Off、亮度语义、返回码、回调时机）与 STM32 版相同，
MSPM0 的硬件差异全部在驱动内部消化。

- 器件：MSPM0G3507，SDK `mspm0_sdk_2_11_00_07`
- 编译：CMake + tiarmclang（已加入根目录 `CMakeLists.txt`）
- 不含 CAN 驱动（当前 SysConfig 没有 MCAN 实例）

## 文件清单

| 文件 | 内容 |
| :--- | :--- |
| `drv_systick.h/.cpp` | SysTick 微秒时基、阻塞延时、`Is_Timer_ExpiredUs`（替代 STM32 的 `drv_dwt`） |
| `drv_led.h/.cpp` | LED：GPIO 开关 / 定时器 PWM 调光 |
| `drv_key.h/.cpp` | 按键轮询消抖状态机 |
| `drv_exti.h/.cpp` | GPIO 中断按 (端口, 引脚) 分发 |
| `drv_buzzer.h/.cpp` | 有源蜂鸣器（GPIO）/ 无源蜂鸣器（PWM 调频） |
| `drv_uart.h/.cpp` | UART：轮询 / 中断 / DMA 收发 |
| `drv_spi.h/.cpp` | SPI：阻塞 / DMA 收发，软件片选可选 |
| `drv_it_bridge.h/.cpp` | 纯 C 桥接，供 `tsk_mspm0g350x_it.c` 调用 |
| `demand.md` | 原始需求说明 |

除本目录外还改了两处：

- 项目根 `CMakeLists.txt`：`target_sources` 加入上述 `.cpp`。
- `User/Task/tsk_mspm0g350x_it.c`：在各 ISR 的 `USER CODE` 区调用 `Drv_*` 入口。

## 类型映射

| STM32 | MSPM0 |
| :--- | :--- |
| `UART_HandleTypeDef*` | `UART_Regs*`（`UART3_INST` / `UART_COMM_INST` / `UART_BLE_INST`） |
| `SPI_HandleTypeDef*` | `SPI_Regs*`（`SPI_IMU_INST`） |
| `TIM_HandleTypeDef*` + `TIM_CHANNEL_x` | `GPTIMER_Regs*` + `DL_TIMER_CC_x_INDEX` |
| `GPIO_TypeDef*` + `uint16_t` | `GPIO_Regs*` + `uint32_t`（`DL_GPIO_PIN_x`） |
| `GPIO_PinState` | `bool`（`true` = 高电平） |
| `DWT->CYCCNT` | SysTick 24 位自由运行计数器（不开中断） |
| `HAL_xxx_Callback` 弱函数 | `Drv_*` C 入口，由 `tsk_mspm0g350x_it.c` 的 ISR 调用 |
| `HAL_StatusTypeDef` | UART 仍返回 `uint8_t`（0/1/2/3 = OK/ERROR/BUSY/TIMEOUT） |

## 使用

### 初始化顺序

1. `SYSCFG_DL_init()`（外设与引脚由 SysConfig 配好）；
2. `SysTick_Init()`（只用 SPI 阻塞超时/延时的话必须调用）；
3. 构造驱动对象（构造函数会登记实例，必须在开中断前完成）；
4. `NVIC_EnableIRQ(...)` 后再开始收发。

```cpp
#include "drv_systick.h"
#include "drv_led.h"
#include "drv_key.h"
#include "drv_buzzer.h"
#include "drv_uart.h"
#include "drv_spi.h"

void TaskInit(void)
{
    SysTick_Init();
    // ... 构造并初始化各驱动
}
```

### LED

本板 LED 低电平点亮（见 `pinout.md`），所以用 `LightLevel::Low`：

```cpp
// 板上 LED 都是 GPIO 控制、低电平点亮
drv::Led led_comm(GPIO_LEDS_LED_COMM_PORT, GPIO_LEDS_LED_COMM_PIN,
                  drv::Led::LightLevel::Low);
led_comm.Init();
led_comm.On();
led_comm.Off();

// PWM 调光版本: 需要一路真正接到 LED 的定时器通道
// drv::Led led_pwm(PWM_MOTOR_INST, GPIO_PWM_MOTOR_C0_IDX, drv::Led::LightLevel::Low);
// led_pwm.SetBrightnessPercent(30.0f);
// float b = led_pwm.GetBrightnessPercent();
```

### 按键

```cpp
drv::Key key1(GPIO_KEY_PORT, GPIO_KEY_KEY1_PIN, drv::Key::TrigLevel::Low);

key1.Init(10);           // 消抖 10 次
// 在 1 ms 节拍中周期调用
key1.TimerPollingCallback();
if (key1.IsPressed()) { /* ... */ }
```

### 蜂鸣器

本板 PA3 接的是**无源**蜂鸣器（PWM_BUZZER = TIMG7 CH0）：

```cpp
drv::BuzzerPassive buzzer(PWM_BUZZER_INST, GPIO_PWM_BUZZER_C0_IDX);
buzzer.Init();
buzzer.SetFrequency(2000);
buzzer.On();
buzzer.Off();

// 有源蜂鸣器（接上硬件时）：GPIO 给电就响
// drv::BuzzerActive buzzer_active(some_gpio_port, some_gpio_pin, drv::BuzzerActive::Level::High);
```

### UART

```cpp
drv::Uart uart(UART_COMM_INST);

static void OnRx(uint8_t *data, uint16_t len)
{
    // data 只在本次回调期间有效
}

uart.Init(drv::Uart::Mode::Polling, drv::Uart::Mode::Interrupt);
uart.SetRxCallback(OnRx);
uart.SetRxModeInterrupt(8);        // 收满 8 字节回调一次
uart.Transmit((const uint8_t *)"hello\r\n", 7);

// 发送：先拷到内部缓冲，可立即释放源数据
uart.TransmitAdd((const uint8_t *)"ok", 2);
```

DMA 模式（本工程 `UART_BLE` 在 SysConfig 里保留 DMA 通道，但**运行时使用中断接收**；
下面的 DMA 配置仅供驱动自测）：

```cpp
drv::Uart uart_ble(UART_BLE_INST);
uart_ble.SetDmaChannels(DMA_CH1_CHAN_ID, DMA_CH0_CHAN_ID);  // TX=CH1, RX=CH0
uart_ble.Init(drv::Uart::Mode::DMA, drv::Uart::Mode::DMA);
uart_ble.SetRxCallback(OnRx);
uart_ble.SetRxModeDma();           // 内部缓冲 256 字节
```

接收帧的结束由 UART 的 **RX 超时中断**判定（SysConfig 里设成 15 个位时间），
字节数由 DMA 目标地址增量算出，等价于 STM32 的 `HAL_UARTEx_ReceiveToIdle_DMA`。

> 注意：DMA 接收的缓冲长度为 256 字节。如果帧很小、速率又低，RX 超时中断
> 没有按预期触发时，回调可能被推迟到缓冲收满，间隔可达秒级。小帧、低速率
> 场景（例如蓝牙控制帧）建议使用中断接收模式。

### SPI

本工程 SPI1 为 **4 线 Mode 0**，用 **GPIO 软件片选（PA12，SysConfig 中配为普通输出）**，
构造时把片选端口/引脚传给驱动，阻塞收发会自动拉低/释放：

```cpp
drv::Spi spi(SPI_IMU_INST, GPIO_IMU_PORT, GPIO_IMU_CS_PIN);
spi.Init();

uint8_t tx[2] = {0x80 | 0x75, 0x00};   // 读 WHO_AM_I
uint8_t rx[2];
spi.TransmitReceive(tx, rx, 2);
```

`TransmitReceive()` 在整笔缓冲期间保持片选有效，适合 IMU 这种一次事务读多字节的器件。
本工程 SPI 不使用 DMA；若其他板子要用 DMA，需在 SysConfig 里给 SPI 配置 DMA 通道、
使能 `DMA_DONE_TX/RX` 与 `TX_EMPTY` 中断，再调用 `SetDmaChannels()`/`TransmitReceiveDma()`。

> SysConfig 的 MOTO4（4 线）模式强制要求配置一个硬件 CS。本工程把 `CS0` 挂到空闲的
> PB20 以满足校验，实际片选仍由 PA12 软件控制；PB20 不应再作他用。

### GPIO 中断

```cpp
void OnImuInt(uint32_t pin) { /* ... */ }

drv::Exti imu_int1(GPIO_IMU_PORT, GPIO_IMU_INT1_PIN);
imu_int1.RegisterCallback(OnImuInt);
```

`RegisterCallback()` 只会清标志并打开该引脚的 NVIC 中断使能；
**边沿极性、上下拉仍必须在 SysConfig 里配置**（当前 INT1/INT2 未配置中断）。

### 时基与延时

```cpp
SysTick_Init();
uint64_t us = SysTick_GetCurrentTimeUs();
SysTick_DelayUs(10);

SoftTimer_t t = {0, 1000};      // 1 ms 周期
if (Is_Timer_ExpiredUs(&t)) { /* 每 1 ms 执行一次 */ }
```

## 中断与 DMA 接线

`User/Task/tsk_mspm0g350x_it.c` 已经接好，重新生成该文件后需要补回：

| ISR | 调用 |
| :--- | :--- |
| `UART3_IRQHandler` / `UART2_IRQHandler` / `UART1_IRQHandler` | 开头 `Drv_Uart_HandleInterrupt(UARTx_INST)` |
| `GROUP1_IRQHandler` | 开头 `Drv_Exti_HandlePending(GPIOA); Drv_Exti_HandlePending(GPIOB);` |

`tsk_mspm0g350x_it.c` 是 C 文件，只能包含纯 C 的 `drv_it_bridge.h`，
不要直接包含 `drv_uart.h` 等带 `namespace` 的头。

驱动入口会一次处理完所有挂起中断，之后的生成代码 `switch` 只会读到
`NO_INTERRUPT`，不会重复处理。`Exti::HandlePending()` 只清已登记实例的引脚；
本工程 QEI 四脚也通过 `drv::Exti` 登记，回调在 BSP 的 `OnEncoderE1/E2` 中更新解码器。

## SysConfig 前提

- **DMA 通道**：本工程 SPI 不使用 DMA；`DMA_CH0`=UART1 RX、`DMA_CH1`=UART1 TX
  保留给 UART_BLE 的驱动自测，运行时 UART_BLE 使用中断接收。使用其他外设的 DMA
  模式时，需先在 SysConfig 里添加 DMA 通道与触发，再 `SetDmaChannels()`。
- UART 的 DMA 模式依赖 `RX_TIMEOUT` 中断作为帧结束；中断模式依赖 `RX` 与 `RX_TIMEOUT`。
- SPI 阻塞收发只要求外设已初始化；使用 SPI DMA 时才需要 SysConfig 使能
  `DMA_DONE_TX/RX`、`TX_EMPTY` 中断与 DMA 触发事件。
- 硬件片选（CS0）由 SPI 外设自动控制；软件片选需要普通 GPIO 输出引脚。

## 已知限制

- **无 CAN 驱动**。
- UART 轮询模式没有真正的超时控制（DriverLib 的阻塞函数不带超时），`time_out` 仅保留接口。
- UART/SPI 的中断/DMA 回调在中断上下文执行，缓冲只在回调期间有效；
  异步发送期间调用方缓冲必须保持有效（`TransmitAdd` 会先复制到内部 256 字节缓冲）。
- UART DMA 接收缓冲固定 256 字节，超过会被截断；帧间隔小于 RX 超时（≈15 位时间，
  115200 下约 130 µs）会被拼成一帧。
- SPI `ReceiveDma` 内部用 256 字节占位缓冲产生时钟，单次长度不能超过 256。
- SPI `TransmitDma` 是单向发送，同时收到的字节会留在 RX FIFO 并在完成后丢弃；
  大数据量发送时若对端有回发，建议改用 `TransmitReceiveDma`。
- SPI 的 DMA 完成判断只看传输计数；软件片选时会等到 `TX_EMPTY` 且总线空闲才释放，
  因此软件片选 + DMA 时需要在 SysConfig 里打开 SPI 的 `TX_EMPTY` 中断。
- 定时器计数时钟来源频率默认取 `CPUCLK_FREQ`（80 MHz）。若定时器接在 ULP 域
  （BUSCLK=40 MHz），用 `BuzzerPassive::SetCounterClockHz()` 或在包含头文件前定义
  `DRV_BUSCLK_HZ` 覆盖。
- `SysTick_Init()` 打开的是自由运行计数器（不开中断）；若有 RTOS 也要用 SysTick 作为
  系统节拍，两者会冲突，需要改用其他定时器做时基。
- `SysTick_DelayUs/DelayMs/DelayS` 是头文件里的 `always_inline` 实现，用于消掉函数调用
  开销；延时语义是"至少等待 N µs"，微秒级短延时仍会有几个周期的循环/读计数器开销。
- GPIO 方式的 `Led::GetBrightnessPercent()` 读的是输出寄存器 `DOUT`，不依赖引脚输入缓冲；
  驱动对象（Uart/Spi/Exti）会登记进静态实例表，必须使用静态存储期。
- 顺带提醒（不属于驱动层）：SysConfig 里 UART2/UART1 的波特率除数是按 40 MHz 算的，
  而 `CPUCLK_FREQ` 是 80 MHz；TIMG0 的 LOAD=499 是按 500 kHz 算的。硬件联调前建议复核
  实际波特率与 1 ms 节拍。
