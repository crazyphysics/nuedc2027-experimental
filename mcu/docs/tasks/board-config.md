# 板级配置与时钟（新板）

## 目标与完成判定

- 按 [pinout.md](../../pinout.md) 配置新板全部功能引脚、时钟与外设。
- 完成判定：`./syscfg-gen.sh` 0 error / 0 warning；`cmake --build build` 通过；自检固件能烧录运行。

## 文件所有权

- 可修改：`my_board.syscfg`、`Core/` 下 SysConfig 生成物、`CMakeLists.txt`。
- 每次改 `.syscfg` 后必须重新运行 `./syscfg-gen.sh`，**不要手改 `Core/` 生成文件**。

## 新板引脚分配

| 功能 | 引脚 | SysConfig 实例 | 说明 |
|---|---|---|---|
| 电机 A | AIN1=**PA16**(飞线), AIN2=PA28 | `PWM_MOTOR` C1/C0 | AT8236 IN1/IN2 原生 PWM 慢衰减；无 STBY |
| 电机 B | BIN1=PB24, BIN2=PA23 | `PWM_MOTOR_B1`(TIMG12 C1) / `PWM_MOTOR_B2`(TIMG8 C0) | 同上，1 kHz；PB0/PB1 未接驱动芯片 |
| 编码器 E1 | E1A=PA2, E1B=PA31 | `GPIO_QEI` | 输入、内部上拉、双边沿 |
| 编码器 E2 | E2A=PA30, E2B=PA29 | `GPIO_QEI` | 四脚全在 PORTA |
| IMU SPI | MISO=PB14, MOSI=PB15, SCK=PB16 | `SPI_IMU` | 4 线 Mode 0，8 MHz |
| IMU 片选 | NSS=PA12 | `GPIO_IMU_CS` | 软件片选，GPIO 输出 |
| IMU 其他 | FSYNC=PA15, INT1=PA14, INT2=PA13 | `GPIO_IMU` | 自检固件暂不使用 |
| UART3 | TX=PB12, RX=PB13 | `UART3` | 板载 CH340 / USB 调试口 |
| UART_COMM | TX=PA21, RX=PA22 | `UART_COMM` | 右上 GH1.25-4P |
| UART_BLE | TX=PB6, RX=PB7 | `UART_BLE` | 蓝牙模块 |
| EEPROM | SDA=PA10, SCL=PA11 | `I2C_EEPROM` | 内部上拉，400 kHz |
| 蜂鸣器 | PA3 | `PWM_BUZZER` | TIMG7 CH0，无源 |
| ADC | PA27 | `ADC_PWR` | 电源分压输入 |
| 巡线 | TRACK1~6 = PA24/PA25/PA26/PB27/PB26/PB25 | `GPIO_TRACK` | 输入、内部上拉 |
| LED | LED_COMM=PB21, LED_BLE=PA4, LED_PWR_1/2/3=PB9/PB10/PB11 | `GPIO_LEDS` | 低电平点亮 |
| 按键 | KEY1=PA17 | `GPIO_KEY` | 内部上拉，按下接地 |
| 调试 | SWDIO=PA19, SWCLK=PA20 | `Board` | DEBUGSS |
| 晶振 | HFXIN=PA5, HFXOUT=PA6 | 未启用 | 新板焊盘未焊，时钟改内部 SYSOSC |

保留悬空输入（无上下拉）：`PA1`、`PA0`、`PA8`、`PA9`、`PB19`。

未配置：`PA7`、`PA18`(BSL)、`PB2`~`PB5`、`PB8`、`PB17`、`PB18`、`PB22`、`PB23`、`PA5/PA6`。

## 时钟

- 内部 `SYSOSC 32 MHz → SYSPLL`（`PLL_PDIV=2`、`PLL_QDIV=10` → VCO 160 MHz）
  `→ CLK2X 320 MHz / 4 = MCLK 80 MHz`，ULPCLK 40 MHz。
- HFXT 关闭（`SYSCTL.forceDefaultClkConfig=true`、`clockTreeEn=true`，去掉 `useHFCLK_Manual/HFCLKSource` 与 HFXT pinFunction，`SYSPLLMUX=SYSPLLMUX_SYSOSC`）。
- `ADC_PWR` 采样时钟改为 `DL_ADC12_CLOCK_SYSOSC`（原 HFCLK 已无源）。
- TIMER_0 硬绑定 TIMG0（1 ms 节拍），避免中断入口落到 `Default_Handler`。

## SysConfig 关键约束

1. **SPI 4 线模式强制要求硬件 CS**：`SPI_IMU` 为 `MOTO4_POL0_PHA0`，SysConfig 要求至少一个 CS，因此把 `CS0` 挂到空闲的 **PB20**；实际 ICM 片选仍由 PA12 软件控制，PB20 不接器件、不要复用。
2. **SPI 不使用 DMA/中断**：IMU 为阻塞收发，CH2/CH3 已删除。
3. **UART_BLE 保留 DMA CH0/CH1**：仅驱动自检用例 20/21 使用，运行时中断接收。
4. **UART RX 必须开内部上拉**：`UART3/UART_COMM/UART_BLE` 的 RX（PB13/PA22/PB7）悬空读 0 会让 `STAT.BUSY` 卡死阻塞发送；`rxPinConfig.enableConfig=true` 且 `internalResistor="PULL_UP"`。
5. **QEI 四脚全在 GPIOA**：中断名为 `GPIO_QEI_INT_IRQN`，GROUP1 只处理 GPIOA（EXTI 自检脚因此使用 PA4）。
6. **I2C EEPROM 使用内部上拉**：板上无外部上拉。
7. **PA18(BSL) 不配置**；**PA1/PB19 固定为 GPIO 输入、无上下拉**。
8. **AT8236 无独立 PWM 脚**：IN1/IN2 直接作为 PWM 输入（慢衰减），电机方向脚均配置为定时器 PWM 输出；`PWM_MOTOR_B1` 使用 TIMG12（32 位，无 prescale、无 shadow），`PWM_MOTOR_B2` 使用 TIMG8（PD0 BUSCLK 40 MHz，divider=8、prescale=5 → 1 MHz）。PB0/PB1 不再配置。

## 验证

```bash
./syscfg-gen.sh        # 期望 0 error
cmake --preset tiarmclang
cmake --build build    # 期望生成 build/my_board.elf
```

生成后重点检查：

- `Core/Inc/ti_msp_dl_config.h` 中 `GPIO_MOTOR_*`、`GPIO_QEI_*`、`GPIO_IMU_*` 与上表一致
- `SPI_IMU` 帧格式为 `DL_SPI_FRAME_FORMAT_MOTO4_POL0_PHA0`
- 不再存在 `DMA_CH2_CHAN_ID` / `DMA_CH3_CHAN_ID`
- `GPIO_QEI_GPIOB_INT_*` 不再生成（四脚全在 PORTA）
