# my_board_64 —— MSPM0G3507 整车控制固件

基于 **MSPM0G3507**（LQFP-64 / PM）的整车控制固件，使用 **CMake + Ninja + tiarmclang** 编译，外设与引脚由 **SysConfig** 生成。

当前版本见 [CHANGELOG.md](CHANGELOG.md)（1.1.0）。

- 引脚唯一事实来源：[pinout.md](pinout.md)
- 通信协议：[../shared/Protocol/protocol.md](../shared/Protocol/protocol.md)
- 后续计划：[TODO.md](TODO.md)
- 硬件 bring-up 历史记录：[docs/tasks/bringup-2026-12-18.md](docs/tasks/bringup-2026-12-18.md)

## 环境

- SDK：`~/ti/mspm0_sdk_2_11_00_07`
- SysConfig：`~/ti/sysconfig_1.28.2`
- 编译器：TI Arm Clang 5.1.1.LTS
- CMake ≥ 3.22 + Ninja

路径不同时：

```bash
export MSPM0_SDK_ROOT=/path/to/mspm0_sdk_2_11_00_07
export SYSCONFIG_CLI=/path/to/sysconfig_1.28.2/sysconfig_cli.sh
```

## 快速开始

```bash
./syscfg-gen.sh
cmake --preset tiarmclang
cmake --build build
jlink-flash -d MSPM0G3507 -f build/my_board.elf
```

> 上电后约 1 秒为陀螺仪零偏校准，期间保持静止；测试电机或按键覆盖功能前请**架空车轮**并限流。

注意：`./syscfg-gen.sh` 会重新生成 `Core/device_linker.cmd` 并把栈大小重置为 512，生成后需要确认 `--stack_size=2048`。

## 启动流程

```
SYSCFG_DL_init()
InterruptInit()
TaskInit()
    BspInit()                   // LED/KEY/蜂鸣器/SPI/I2C/UART/电机/编码器/ADC
    TimRegister1msCallback()    // 先启动 1 ms 节拍, 供校准期 LED 慢闪和 MIDI 使用
    Robot::Init()
        LED/MIDI 初始化, 系统状态进入“校准”
        底盘、MiniPC/CRSF、ADC、IMU 初始化
        IMU 100 Hz 采 100 帧完成陀螺仪零偏校准
        EEPROM MAGIC 状态检查, 更新系统状态并播放开机音效
while (1) { TaskLoop(); }       // 100 Hz IMU 处理、UART DMA 轮询、电池采样、调试 CLI
```

10 ms 控制回调：遥控链路存活检测、归一化目标限幅、底盘 PID、KEY1 覆盖、遥测上报。

## 功能模块

```
User/
├── main.cpp
├── Task/                       # 板级初始化、1 ms→10 ms 控制节拍
├── Bsp/                        # 板级对象（电机、编码器、IMU、EEPROM、UART 等）
├── Driver/                     # UART/SPI/I2C/SysTick/LED/KEY/EXTI/Buzzer 驱动
├── Device/                     # AT8236、QEI、ICM42670、Battery、Eeprom、MIDI、Music
├── Module/
│   ├── Chassis/                # 差速运动学、速度环 PID、编码器滤波、堵转检测
│   ├── IMU/                    # 上电陀螺仪零偏校准与处理数据（滤波接口预留）
│   ├── MiniPC/                 # USB UART3 DMA 链路、100 Hz 遥测
│   ├── Bluetooth/              # 蓝牙链路（保留，未启用）
│   └── Indicators/             # 5 颗 LED 与提示音管理系统
└── Interact/                   # Robot 整车整合、CRSF/MiniPC 策略、调试 CLI
```

`../shared/` 为 MCU 与上位机共用的算法/协议库；协议载荷物理量为国际单位制 `float`
（`MotionSensing` 32 B、`OperatingStatus` 12 B、`ControlCommand` 8 B），详见协议文档。

## 控制与状态

- **遥控来源**：默认 `kMiniPc`（UART3，115200，USB 串口，DMA 收发）；可切换为 CRSF。
  MiniPC 超过 100 ms 无合法 `ControlCommand` 判离线，目标清零。
- **IMU**：`mod::Imu` 持有 `dev::ICM42670` 引用，每次上电用 100 帧校准陀螺仪三轴零偏。
- **电池**：PA27 ADC 测 1/11 分压，3S 锂电 9.0~12.6 V 映射 0~100%，
  滑动窗口均值滤波默认 8 点（`SetAverageWindow(1~32)`）。
  电量 `<10%` 时拒绝速度目标并清除电机状态位。
- **电机堵转**：`Chassis::StallConfig` 三个阈值可配置，
  默认 `|占空比| >= 0.3`、`|电机角速度| <= 20 rad/s`、持续 `300 ms` 判定堵转，
  堵转轮状态位清 0，解除后自动恢复。
- **EEPROM**：24C32/24C64，I2C0 400 kHz 阻塞轮询。前 20 字节总 MAGIC 自检通过后才允许写入；
  前 32 字节保护，应用区从偏移 32 开始。**目前仅有驱动接口，尚未接入业务读写。**
- **指示灯**：

  | LED | 含义 |
  |---|---|
  | `LED_BLE` | 遥控链路在线常亮 / 离线熄灭 |
  | `LED_COMM` | 正常常亮 / 校准慢闪 / 故障快闪 |
  | `LED_PWR_1/2/3` | 电量三格：≥75% 全亮、≥50% 两格、≥10% 一格、<10% 快闪 |

- **提示音**：开机成功/失败、链路上/离线、低电量、外设故障、电机堵转（持续每 0.8 s）；
  默认按 MIDI 队列播放，可用 `Indicators::SetSoundPreempt(true)` 切换为优先级抢占。

## 引脚分配

| 功能 | 引脚 |
|---|---|
| 电机 A | AIN1=PA16（飞线，TIMA1 C1）, AIN2=PA28（TIMA1 C0） |
| 电机 B | BIN1=PB24（TIMG12 C1）, BIN2=PA23（TIMG8 C0） |
| 编码器 E1 | E1A=PA2, E1B=PA31 |
| 编码器 E2 | E2A=PA30, E2B=PA29 |
| IMU SPI | MISO=PB14, MOSI=PB15, SCK=PB16 |
| IMU 片选/控制 | CS=PA12(软件), FSYNC=PA15, INT1=PA14, INT2=PA13 |
| UART3（USB 串口） | TX=PB12, RX=PB13（板载 CH340，RX 内部上拉） |
| UART_COMM | TX=PA21, RX=PA22 |
| UART_BLE | TX=PB6, RX=PB7 |
| EEPROM | SDA=PA10, SCL=PA11 |
| 蜂鸣器 | PA3 |
| ADC | PA27（电池 1/11 分压） |
| 巡线 | PA24/PA25/PA26/PB27/PB26/PB25（暂无驱动） |
| LED | PB21/PA4/PB9/PB10/PB11（低电平点亮） |
| 按键 | PA17 |
| 调试 | SWDIO=PA19, SWCLK=PA20 |
| 晶振 | PA5/PA6 未焊，使用内部 SYSOSC + SYSPLL（MCLK 80 MHz） |

## SysConfig 注意事项

- **SPI 为 4 线 Mode 0**；MOTO4 硬件 `CS0` 挂到空闲 PB20，实际片选为 PA12 软件控制，PB20 不要复用。
- **SPI 不使用 DMA/中断**，IMU 为阻塞收发。
- **UART3（USB 串口）DMA**：RX=CH2、TX=CH3；RX 由主循环轮询 DMA 已搬运字节，不依赖 RX 超时中断。
- **UART_BLE** 使用 DMA CH0/CH1。
- **UART RX 必须开内部上拉**，否则悬空读 0 导致 `STAT.BUSY` 卡死阻塞发送。
- **电机 PWM**：A/B1 通道 20 kHz，B2 通道 40 kHz（AT8236 慢衰减）。
- **栈大小**：`Core/device_linker.cmd` 中 `--stack_size=2048`，重新生成 SysConfig 后要确认未被改回 512。
- QEI 四脚全在 PORTA，中断宏为 `GPIO_QEI_INT_IRQN`。
- I2C EEPROM 使用内部上拉；PA18(BSL) 不配置。

改 `.syscfg` 后必须重新运行 `./syscfg-gen.sh`，不要手改 `Core/` 下的生成文件。

## 常见问题

**cmake 报找不到 `ti_msp_dl_config.c` / `device_linker.cmd`**
→ 先运行 `./syscfg-gen.sh`。

**改了引脚但代码里还是旧宏**
→ 重新生成并重新编译。

**烧录失败**
→ 检查 J-Link 接线/供电；可用 VS Code 任务 `JLink: Flash`。

**IMU 读不到 0x67 或校准失败**
→ 查 PA12 片选、MISO 接线、4 线模式切换；上电校准 1 秒内保持静止。

**MiniPC 频繁掉线**
→ 确认 UART3 使用 DMA（CH2/CH3）、主循环正常调用 `Minipc::TaskLoop()`；
  检查 `Core/device_linker.cmd` 栈大小是否为 2048。
