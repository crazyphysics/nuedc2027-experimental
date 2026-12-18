# my_board_64 —— MSPM0G3507 硬件自检固件

新板 **MSPM0G3507**（LQFP-64 / PM）的纯硬件测试工程，使用 **CMake + Ninja + tiarmclang** 编译，外设与引脚由 **SysConfig** 生成。

本工程与 `main_control`（整车业务固件）分开维护，**只编译驱动 / 设备 / BSP / 自检**，不编译差速底盘、蓝牙控制、MIDI 等应用层。上电后自动运行硬件自检，结果留在内存，用 J-Link 读取。

- 引脚唯一事实来源：[pinout.md](pinout.md)
- 进度与测试状态：[docs/progress.md](docs/progress.md)
- 硬件测试清单：[docs/tasks/hardware-test.md](docs/tasks/hardware-test.md)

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

> 自检会输出电机 PWM 与蜂鸣器声音，烧录前请**架空车轮**并限流。

## 自检流程

```
SYSCFG_DL_init()
InterruptInit()
TaskInit()
    BspInit()          // LED/KEY/蜂鸣器/SPI/UART/电机/编码器
    DrvTestInit()      // 驱动自检 1~23  -> drv_test_*
    ImuTestInit()      // IMU 自检       -> icm_test_*
while (1) { TaskLoop(); }   // 空
```

## 结果读取（J-Link）

| 符号 | 含义 |
|---|---|
| `drv_test_count` / `drv_test_fail` | 执行项数 / 失败项数 |
| `drv_test_id[]` / `drv_test_result[]` | 测试编号 / 0=SKIP 1=PASS 2=FAIL |
| `drv_test_actual[]` / `drv_test_expected[]` | 实测 / 期望 |
| `icm_init_ready` / `icm_init_status` / `icm_init_ms` | IMU 初始化结果 |
| `icm_who_value` | WHO_AM_I，期望 `0x67` |
| `icm_data_count` | 500 ms 采样帧数 |
| `icm_ax/ay/az/gx/gy/gz/temp_mc` | 最近一帧物理量（×1000） |

## 目录结构（参与编译）

```
.
├── my_board.syscfg          # 外设/引脚/时钟唯一配置源
├── pinout.md                # 新板引脚表
├── CMakeLists.txt           # 只编译自检所需源文件
├── Core/                    # SysConfig 生成物 + 启动文件
├── User/
│   ├── main.cpp
│   ├── Task/                # 自检调度 + 中断入口
│   ├── Bsp/                 # 板级对象
│   ├── Device/              # AT8236 / QEI / ICM42670
│   └── Driver/              # 外设驱动 + test/
├── scripts/open-sysconfig.sh
├── syscfg-gen.sh
└── build/
```

`User/Interact/`、`User/Module/`、`../shared/Protocol/`、`dev_music.*`、`dev_midi.*` 保留作参考，未加入编译。

## 引脚分配

| 功能 | 引脚 |
|---|---|
| 电机 A | AIN1=PA16（飞线，替代坏 PA1，TIMA1 C1）, AIN2=PA28（TIMA1 C0） |
| 电机 B | BIN1=PB24（TIMG12 C1）, BIN2=PA23（TIMG8 C0） |
| 悬空输入 | PA1、PB19、PA0、PA8、PA9（无上下拉） |
| 编码器 E1 | E1A=PA2, E1B=PA31 |
| 编码器 E2 | E2A=PA30, E2B=PA29 |
| IMU SPI | MISO=PB14, MOSI=PB15, SCK=PB16 |
| IMU 片选/控制 | CS=PA12(软件), FSYNC=PA15, INT1=PA14, INT2=PA13 |
| UART3 | TX=PB12, RX=PB13（板载 CH340，RX 内部上拉） |
| UART_COMM | TX=PA21, RX=PA22（RX 内部上拉） |
| UART_BLE | TX=PB6, RX=PB7（RX 内部上拉） |
| EEPROM | SDA=PA10, SCL=PA11 |
| 蜂鸣器 | PA3 |
| ADC | PA27 |
| 巡线 | PA24/PA25/PA26/PB27/PB26/PB25 |
| LED | PB21/PA4/PB9/PB10/PB11（低电平点亮） |
| 按键 | PA17 |
| 调试 | SWDIO=PA19, SWCLK=PA20 |
| 晶振 | PA5/PA6 未焊，改用内部 SYSOSC + SYSPLL（MCLK 80 MHz） |

## SysConfig 注意事项

- **SPI 为 4 线 Mode 0**；MOTO4 强制要求硬件 CS，`CS0` 挂到空闲 **PB20**，实际片选仍是 PA12 软件控制，PB20 不要复用。
- **SPI 不使用 DMA/中断**，IMU 为阻塞收发。
- UART_BLE 保留 DMA CH0/CH1，仅自检用例 20/21 使用。
- **UART RX 必须开内部上拉**，否则悬空读 0 导致 `STAT.BUSY` 卡死阻塞发送。
- **AT8236 无独立 PWM 脚**：电机方向脚直接作 1 kHz PWM 输出（慢衰减）；PB0/PB1 未接驱动芯片。
- QEI 四脚全在 PORTA，中断宏为 `GPIO_QEI_INT_IRQN`。
- I2C EEPROM 使用内部上拉；PA18(BSL) 不配置。

> 完整 bring-up 记录见 [docs/tasks/bringup-2026-12-18.md](docs/tasks/bringup-2026-12-18.md)。

改 `.syscfg` 后必须重新运行 `./syscfg-gen.sh`，不要手改 `Core/` 下的生成文件。

## 常见问题

**cmake 报找不到 `ti_msp_dl_config.c` / `device_linker.cmd`**
→ 先运行 `./syscfg-gen.sh`。

**改了引脚但代码里还是旧宏**
→ 重新生成并重新编译。

**烧录失败**
→ 检查 J-Link 接线/供电；可用 VS Code 任务 `JLink: Flash`。

**IMU 读不到 0x67**
→ 查 PA12 片选、MISO 接线、4 线模式切换；详见 [hardware-test.md](docs/tasks/hardware-test.md)。
