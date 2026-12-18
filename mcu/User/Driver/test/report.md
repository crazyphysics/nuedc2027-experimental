# 驱动层测试报告（当前自检固件）

> 本文件记录**当前自检固件**的实测结果。
> 旧板（40 MHz 晶振、旧引脚、SPI DMA 25 项）的历史结论已不适用于新板，
> 仅在需要追溯时参考 git/旧副本。

## 测试环境

| 项目 | 填写 |
|---|---|
| 日期 | 2026-12-18 ~ 2026-12-19 |
| 板号 | 新板 MSPM0G3507 LQFP-64(PM) |
| 晶振/时钟 | 未焊 HFXT，内部 SYSOSC + SYSPLL，MCLK 80 MHz |
| 固件 | `build/my_board.elf`（`main_control_test` HEAD） |
| 调试器 | J-Link，`halt` 后读 `drv_test_*` / `icm_test_*` / `uart_test_*` |

## 自动测试项

| 编号 | 内容 | 期望 | 实测 | 结论 |
|---|---|---|---|---|
| 1 | SysTick 1 ms 时间戳 | 误差 ≤ 200 µs | ≈1188 µs | PASS |
| 2 | `DelayUs(1000)` | 900~1200 µs | ≈1052 µs | PASS |
| 3 | `DelayMs(10)` | 9~11.5 ms | ≈10051 µs | PASS |
| 4 | 软件定时器 | 不提前、到点触发 | 1 | PASS |
| 5 | `GetDeltaT` | ≈2 ms | ≈2001 µs | PASS |
| 6 | 1 kHz PWM 定时器互校 | 100 次回绕 | 100 | PASS |
| 7 | LED GPIO 亮灭 | 关高开低 | 0 | PASS |
| 8 | LED 亮度百分比 | 100/0 | 100000 | PASS |
| 9 | KEY 状态机 | 按下/释放正确 | 7 | PASS |
| 10 | EXTI 硬件路径 | 回调 2 次 | 2（测试脚改 LED_BLE PA4） | PASS |
| 11 | EXTI 直接分发 | 回调 1 次 | 1 | PASS |
| 12 | LED PWM 比较值 | 0 / LOAD | 0 / 499（借 TIMG7，按实际 LOAD 判定） | PASS |
| 13 | LED PWM 亮度 | 30%±1 | 30% | PASS |
| 14 | 无源蜂鸣器 LOAD | 499 | 499 | PASS |
| 15 | 无源蜂鸣器占空比 | 499 / 249 | 499/249 | PASS |
| 16 | 蜂鸣器频率 | 4 kHz±1% | 4000 | PASS |
| 17 | 有源蜂鸣器（PA12） | 电平翻转正确 | 0 | PASS |
| 18 | UART_COMM 轮询发送 | 完成且空闲 | 1 | PASS |
| 19 | UART_COMM 中断发送 | 连续两次成功 | 0 | PASS |
| 20 | UART_BLE DMA 发送 | CH1 完成关闭 | 1 | PASS |
| 21 | UART_BLE DMA 接收启停 | CH0 正确启停 | 11 | PASS |
| 22 | SPI 阻塞发送 | `Ok` | 0 | PASS |
| 23 | SPI 阻塞全双工 | `Ok` | 0 | PASS |
| IMU | 初始化 + WHO_AM_I + 采样 | `0x67`，帧数 > 0 | 0x67 / 127~131 帧 | PASS |

## 结果汇总

```text
drv_test_done  = 1
drv_test_count = 23
drv_test_fail  = 0

icm_init_ready  = 1
icm_init_status = 0
icm_init_ms     = 64~65
icm_who_value   = 0x67
icm_data_count  = 127~131
icm_ax/ay/az    ≈ -1.6 / 1.7 / 9.9~10.0  (m/s^2)
icm_gx/gy/gz    ≈ -0.09 / 0.09 / -0.08   (rad/s)
icm_temp_mc     ≈ 20400~20800            (m°C)
```

## 失败项记录

| 编号 | 实测 | 期望 | 原因 | 影响 | 处理 |
|---|---|---|---|---|---|
| 10（首轮） | 0 | 2 | GROUP1 ISR 只分发 GPIOA，测试脚为 GPIOB PB21 | 仅自检失败 | 改测试脚 PA4(LED_BLE) |
| 18（首轮，自检卡死） | — | — | UART RX 悬空读 0，`STAT.BUSY` 恒 1 | 自检停在阻塞发送 | UART RX 开内部上拉 |
| 12/13（改电机 PWM 后） | load 499 | 999 | LED PWM 改借 TIMG7，BSP 初始化把 LOAD 改为 499 | 自检失败 | 按实际 LOAD 动态判定 |

## USB 串口测试（UART3 + CH340 + PC）

- 日期：2026-12-19；端口 `/dev/ttyUSB0`（CH340，`1a86:7523`），115200 8N1。
- 固件：`User/Driver/test/test_uart.cpp`，J-Link 写 `uart_test_cmd=1` 启动 UART3 回显
  （中断接收 1 字节回调入 512 字节环形缓冲，主循环用中断发送发回）；`uart_test_cmd=9` 停止并恢复。
- PC：`python3 serial_tool/uart_test.py --port /dev/ttyUSB0 --baud 115200 --frames 100`
- 结果：

```text
[ OK ] len 1/4/16/64/128 x zero/ff/inc/rand (20 帧)
[ OK ] burst 100 frames x 16 bytes
port=/dev/ttyUSB0 baud=115200 frames=120 ok=120 timeouts=0 mismatch_bytes=0 rx_bytes=2452
RESULT: PASS
```

- 固件计数：`uart_test_rx_bytes = 2452`、`uart_test_tx_bytes = 2452`、`uart_test_overflow = 0`，与 PC 一致。
- 未进行项：UART_COMM 外接/回环、UART_BLE 收发与 420000（本轮用户明确只测 USB 串口）。

## 电机 / 编码器 / PID（2026-12-18）

见 `docs/tasks/hardware-test.md` 文末“第二批”与 `docs/tasks/bringup-2026-12-18.md`：
A/B 20%/50%/100% 正反转计数/方向正常，PID ±10 rad/s 稳态误差 <0.4%（详见该文档表格）。

## 人工确认项

见 `docs/tasks/hardware-test.md`：蜂鸣器听音已通过；LED 目视、KEY1 实际按键、EEPROM、ADC、巡线、蓝牙链路待测。

## 结论

- [x] 自动自检全部 PASS（23/23）
- [x] IMU 正常（WHO_AM_I=0x67，采样正常）
- [x] 电机/编码器/PID 通过（见 bringup 文档；B 编码器少量非法跳变待硬件处理）
- [x] USB 串口（UART3+CH340）115200 回显通过
- [ ] 其余人工项待测
