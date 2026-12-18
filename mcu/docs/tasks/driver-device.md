# 驱动 / 设备 / BSP（自检工程）

## 目标

- 提供 UART、SPI、LED、Key、Buzzer、Exti、SysTick 驱动。
- 提供 AT8236 双路电机、正交编码器、ICM-42670-P 设备类。
- BSP 创建全部板级对象并接好中断；测试入口只调用 `BspInit()` + 两个自检函数。

## 文件范围

- `User/Driver/`：外设驱动（`drv_*.h/.cpp`）与 `test/`
- `User/Device/`：`dev_motor`、`dev_qei.h`、`dev_icm42670`
- `User/Bsp/`：`bsp.h/.cpp`
- 应用层 `User/Interact/`、`User/Module/`、协议、MIDI/Music **不参与编译**。

## BSP 对象

```cpp
extern drv::Led led_comm;      // PB21, 低电平点亮
extern drv::Led led_ble;       // PA4
extern drv::Led led_pwr_1/2/3; // PB9/PB10/PB11
extern drv::Key key1;          // PA17, 内部上拉, 按下接地
extern drv::BuzzerPassive buzzer; // PA3, TIMG7 CH0
extern drv::Uart uart3;        // PB12/PB13
extern drv::Uart uart_comm;    // PA21/PA22
extern drv::Uart uart_ble;     // PB6/PB7

extern drv::Spi spi;           // SPI1 4线, PB14/15/16, 软件片选 PA12
extern dev::ICM42670 imu;      // 阻塞 SPI

extern dev::At8236 motor_a;    // AIN1=PA16(TIMA1 C1), AIN2=PA28(TIMA1 C0)
extern dev::At8236 motor_b;    // BIN1=PB24(TIMG12 C1), BIN2=PA23(TIMG8 C0)
extern dev::QuadratureDecoder encoder_e1; // PA2/PA31
extern dev::QuadratureDecoder encoder_e2; // PA30/PA29
```

## 关键实现

### AT8236

- `MotorBase::SetDuty()` 只保存目标值；`TimerUpdateCallback()` 才写硬件。
- `dev::At8236` 接口为 **IN1/IN2 原生 PWM 慢衰减**（AT8236 无独立 PWM 脚）：
  - 正转 `IN1 恒高, IN2 高占比 1-duty`
  - 反转 `IN2 恒高, IN1 高占比 1-|duty|`
  - 滑行两路恒低、刹车两路恒高；每个 IN 引脚各接一个定时器 PWM 通道
  - `Brake()`：`IN1=IN2=1`；`Coast()`：`IN1=IN2=0`
- TB6612 类已删除。

### 正交编码器

- `Update(a, b)` 在 EXTI 回调里更新计数；`TimerUpdateCallback(dt)` 计算电机轴角速度。
- `SetCountsPerRev(encoder_lines * 4)`，自检工程由测试代码/应用决定是否设置。
- 四脚均通过 `drv::Exti` 登记，GROUP1 中断统一分发。

### ICM-42670-P

- 4 线 SPI Mode 0，8 MHz，PA12 软件片选由 `drv::Spi` 管理。
- `Init()` 阻塞：软复位 → 盲写 `DEVICE_CONFIG=0x04` 切 4 线 → WHO_AM_I → 量程/ODR → `PWR_MGMT0` → 60 ms。
- `Read()` 阻塞读 0x09~0x16 共 14 字节，结果缓存，`GetData()` 取最新一帧。
- 无 DMA、无中断、无异步状态机。

### UART

- UART3 / UART_COMM / UART_BLE 运行时均为中断收发。
- UART_BLE 的 DMA CH0/CH1 仅保留给自检用例 20/21。

## 自检入口

`User/Task/tsk_config_and_callback.cpp`：

```cpp
TaskInit():
    BspInit();
    DrvTestInit();   // test_driver.cpp，1~23
    ImuTestInit();   // test_icm42670.cpp
```

两个入口都是弱符号，测试文件未编译时自动跳过。

## 测试项与驱动映射

| 编号 | 驱动/设备 |
|---|---|
| 1~6 | `drv_systick`、PWM 定时器 |
| 7/8、12/13 | `drv_led`（GPIO / PWM） |
| 9 | `drv_key` |
| 10/11 | `drv_exti` |
| 14~17 | `drv_buzzer`、GPIO |
| 18/19 | `drv_uart`（轮询/中断） |
| 20/21 | `drv_uart` + DMA（UART_BLE） |
| 22/23 | `drv_spi`（阻塞） |
| IMU | `dev_icm42670` |

## 未覆盖的硬件项

自检代码不驱动/判断以下项目，需按 [hardware-test.md](hardware-test.md) 手动测试：

- 电机正反转、PWM 通道对应、AT8236 慢衰减
- 编码器计数方向与减速比
- I2C EEPROM 读写
- ADC 电源采样
- 巡线 6 路输入
- LED_PWR_2/3、UART3 USB 口、蓝牙链路

## 已知问题

- 自检用例 17 借用 IMU 片选 PA12 做普通 GPIO 翻转；测试结束后 PA12 恢复高电平。
- 用例 10 会重设 GPIOA/B 边沿极性，已同步新 QEI 引脚。
- 用例 22/23 构造的 `drv::Spi` 不传软件片选，只验证 SPI 外设收发状态，不对 ICM 做事务。
- 编码器方向已实测：E1↔motor_a、E2↔motor_b，`SetDuty>0` 计数递增、`kALeading` 为正。
- 编码器回调已改为一次读取 `GPIO_QEI_PORT->DIN31_0` 原子采样（commit `31428aa`）。
- 测试工具见 `test/test_motor.cpp`（固件定时电机/编码器/PID 测试）。
