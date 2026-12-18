# 驱动层测试计划

针对 `User/Driver` 下的 MSPM0 驱动适配层。测试代码放在本目录，
由 `CMakeLists.txt` 直接加入自检固件，入口为 `DrvTestInit()`。

## 测试环境与前提

- 目标板：MSPM0G3507 **最小系统板**，除 SWD（J-Link）外不接任何外设。
- 因此所有测试都必须是**自包含**的：
  - 用芯片内部定时器 / SysTick 验证时基；
  - 用 GPIO 的 `DOUT` 寄存器读回验证输出型驱动；
  - 在测试中临时给输出引脚打开输入缓冲（`IOMUX_PINCM_INENA`），
    用“同一引脚输出→输入”的方式验证按键消抖与 GPIO 中断；
  - UART/SPI 只验证“调用是否完成、寄存器状态是否正确”，
    外部无设备，无法做真实收发数据和总线电平校验。
- 测试在 `TaskInit()` 里一次性执行（约 150 ms），结果写入 RAM 中的全局数组，
  由 J-Link 直接读内存查看。`TaskLoop()` 不做事。

## 如何开关测试（一行注释）

`CMakeLists.txt` 中：

```cmake
set(DRV_TEST_SOURCES
  User/Driver/test/test_driver.cpp     # 不需要测试时注释掉这一行
)
target_sources(${PROJECT_NAME} PRIVATE ${DRV_TEST_SOURCES})
```

测试入口通过**弱符号**挂到任务框架上（`User/Task/tsk_config_and_callback.cpp`）：

```cpp
extern "C" void DrvTestInit(void) __attribute__((weak));
extern "C" void DrvTestLoop(void) __attribute__((weak));
```

注释掉测试源文件后弱符号为 `nullptr`，不会链接报错，正式代码自动恢复。

## 结果存放约定

`test_driver.cpp` 中定义（`extern "C"`，`volatile`）：

| 符号 | 含义 |
| :--- | :--- |
| `drv_test_done` | 1 = 全部测完 |
| `drv_test_count` | 已记录条数 |
| `drv_test_fail` | 失败条数 |
| `drv_test_id[i]` | 第 i 条测试编号（见下表） |
| `drv_test_result[i]` | 0 = SKIP，1 = PASS，2 = FAIL |
| `drv_test_actual[i]` | 实测值 / 位编码 |
| `drv_test_expected[i]` | 期望值 |

读取方式（J-Link 命令行，先 halt）：

```text
JLinkExe -device MSPM0G3507 -if SWD -speed 4000
> connect
> halt
> mem32 <drv_test_done 地址> 1
> mem32 <drv_test_count 地址> 1
> mem32 <drv_test_fail 地址> 1
> mem32 <drv_test_id 地址> N      # N 为记录条数
> mem32 <drv_test_result 地址> N
> mem32 <drv_test_actual 地址> N
> mem32 <drv_test_expected 地址> N
> exit
```

地址从 ELF 反查：

```bash
tiarmnm build/my_board.elf | grep drv_test
```

## 测试项与判据

| ID | 驱动 | 测试内容 | 期望 |
| :-- | :--- | :--- | :--- |
| 1 | systick | 100 次 `DelayUs(10)` 后时间戳单调递增 | 总时长 1000 µs，容差 ±200 |
| 2 | systick | `DelayUs(1000)` 精度 | 900–1200 µs |
| 3 | systick | `DelayMs(10)` 精度 | 9000–11500 µs |
| 4 | systick | `Is_Timer_ExpiredUs` 到期前 false / 到期后 true | 编码 1（仅到期后为真） |
| 5 | systick | `GetDeltaT` 在 2000 µs 延时上的读数 | 1800–2200 µs |
| 6 | systick | 与 TIMA0 1 kHz PWM 计数器互校：100 ms 内的回绕次数 | 100 ±2 次 |
| 7 | led | GPIO 方式：`Init/On/Off` 后 `DOUT` 电平 | 关=高，开=低，再关=高 |
| 8 | led | GPIO 方式 `GetBrightnessPercent` | 开=100，关=0 |
| 9 | key | `TrigLevel::High`，消抖 3 次：低→高→低 | 未按→按下→松开 |
| 10 | exti | 同一引脚产生下降沿+上升沿，回调次数 | 2 |
| 11 | exti | `HandleIrq()` 直接分发（不经过硬件） | 1 |
| 12 | led | PWM 方式（TIMA1 C0, LOAD=999，低电平点亮）：关/开比较值 | 关=0（恒高），开=999（恒低） |
| 13 | led | PWM 亮度 30% 的比较值与回读亮度 | 比较值 299，回读 30%±1 |
| 14 | buzzer | `BuzzerPassive::Init()` 后 LOAD | 499（2 kHz @ 1 MHz） |
| 15 | buzzer | 静音/发声比较值 | 静音=499，发声=249 |
| 16 | buzzer | `SetFrequency(4000)` 后 `GetFrequency` | 3960–4040 Hz |
| 17 | buzzer | `BuzzerActive` 的 `Init/On/Off` 与 `DOUT` | 关=0，开=1，再关=0 且 `IsOn` 同步 |
| 18 | uart | `UART_COMM` 轮询发送 4 字节 | 返回 0，10 ms 内 TX 完成 |
| 19 | uart | `UART_COMM` 中断发送 4 字节后可立即再次发送 | 两次返回 0 |
| 20 | uart | `UART_BLE` DMA 发送 4 字节 | 返回 0，DMA CH1 完成后自动关闭 |
| 21 | uart | `UART_BLE` DMA 接收挂起/停止 | CH0 先使能，停止后关闭 |
| 22 | spi | 阻塞发送 4 字节 | `Status::Ok` |
| 23 | spi | 阻塞全双工 8 字节（MISO 悬空，只验证时序完成） | `Status::Ok` |

## 无法在本板完成、需要接线的项

以下内容本次**不测试**，仅记录在 `README.md` 的限制里：

- UART 实际收发数据（需要把 TX/RX 短接或接 USB-TTL）；
- SPI 与真实从设备通信（自检 22/23 只验证外设状态，IMU 由 `test_icm42670.cpp` 单独验证）；
- 外部中断的真实外部信号（本次用同一引脚自触发替代）；
- 蜂鸣器实际发声、LED 实际亮度（本次只验证寄存器与输出位）。

## 预期整体结果

- `drv_test_done == 1`、`drv_test_count == 23`、`drv_test_fail == 0` 为全部通过。
- IMU 自检另见 `test_icm42670.cpp`，结果在 `icm_test_*`。
- 有任何 FAIL 时，在 `report.md` 中记录：测试编号、实测值、期望值、
  问题原因、影响范围、建议解决方案；**不修改 `drv_*` 源文件**。
