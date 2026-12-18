# 硬件测试固件进度

## 项目定位

本工程是 **MSPM0G3507 新板的纯硬件自检固件**，与 `main_control`（整车业务固件）分开维护。

- 只包含 Driver / Device / BSP / 测试入口，**不编译**差速底盘、蓝牙控制、MIDI 等应用层。
- 上电后自动跑完驱动层与 IMU 自检，结果留在内存里，用 J-Link 读取。
- 用于验证新板引脚、时钟、外设、电机驱动（AT8236）与 IMU（4 线 SPI 阻塞）是否正常。

## 硬件与环境

- 器件：`MSPM0G3507`，LQFP-64(PM)
- 板子：新板，引脚以 [pinout.md](../pinout.md) 为准
- MSPM0 SDK：`~/ti/mspm0_sdk_2_11_00_07`
- SysConfig：`~/ti/sysconfig_1.28.2`
- 编译器：TI Arm Clang 5.1.1.LTS
- 构建：CMake ≥ 3.22 + Ninja，预设 `tiarmclang`

## 构建与烧录

```bash
./syscfg-gen.sh
cmake --preset tiarmclang
cmake --build build
jlink-flash -d MSPM0G3507 -f build/my_board.elf
```

> 自检会驱动电机 PWM、蜂鸣器和 UART，**烧录测试前请架空车轮**，并确认电机电源限流。

## 工程结构（实际参与编译）

```
User/
├── main.cpp                  # SYSCFG 初始化 + 中断使能 + TaskInit
├── Task/
│   ├── tsk_config_and_callback.cpp   # 自检调度: BspInit -> DrvTestInit -> ImuTestInit
│   └── tsk_mspm0g350x_it.c           # 中断入口
├── Bsp/
│   └── bsp.cpp/.h            # 板级对象与 1 ms 节拍
├── Device/
│   ├── dev_motor.cpp/.h      # AT8236 双路电机 + 速度环
│   ├── dev_qei.h             # 正交解码
│   ├── dev_midi.cpp/.h       # 无源蜂鸣器 MIDI 播放(自检听音)
│   ├── dev_music.cpp/.h      # 乐理/音高换算与曲谱
│   └── dev_icm42670.cpp/.h   # ICM-42670-P，4 线 SPI 阻塞
├── Driver/                   # UART/SPI/LED/KEY/Buzzer/EXTI/SysTick 驱动
│   └── test/
│       ├── test_driver.cpp   # 驱动自检 1~23 + 蜂鸣器提示音
│       ├── test_icm42670.cpp # IMU 自检
│       └── test_motor.cpp    # 固件定时电机/编码器/PID 测试(J-Link 命令触发)

共享包 `../shared/`（通过 CMake 目标 `nuedc_shared` 接入）：
Algorithm/（PID / 数学工具）、Protocol/（上下位机通信协议）。

未参与编译（保留作参考）：
User/Interact/、User/Module/、../shared/Protocol/
```

## 自检执行顺序

`TaskInit()`：

1. `BspInit()`：SysTick、LED、KEY、蜂鸣器、SPI、UART3/COMM/BLE、编码器、两路 AT8236
2. `DrvTestInit()`：驱动自检 1~23，结果写入 `drv_test_*`
3. `ImuTestInit()`：IMU 初始化、WHO_AM_I、500 ms 连续采样，结果写入 `icm_test_*`

全部为阻塞执行；`TaskLoop()` 为空，测试完成后程序停在主循环。

## 结果读取（J-Link）

| 符号 | 含义 |
|---|---|
| `drv_test_done` | 驱动自检完成标志 |
| `drv_test_count` / `drv_test_fail` | 已执行项数 / 失败项数 |
| `drv_test_id[]` | 测试编号 |
| `drv_test_result[]` | 0=SKIP 1=PASS 2=FAIL |
| `drv_test_actual[]` / `drv_test_expected[]` | 实测值 / 期望值 |
| `icm_test_done` | IMU 自检完成 |
| `icm_init_ready` / `icm_init_status` / `icm_init_ms` | IMU 初始化结果与耗时 |
| `icm_who_value` | WHO_AM_I，期望 `0x67` |
| `icm_data_count` | 500 ms 内成功采样帧数 |
| `icm_ax/ay/az/gx/gy/gz/temp_mc` | 最近一帧物理量（×1000） |

## 自检项一览

| 编号 | 内容 | 期望 |
|---|---|---|
| 1 | SysTick 毫秒时间戳 | 1 ms 间隔误差 ≤ 200 µs |
| 2 | `DelayUs(1000)` | 900~1200 µs |
| 3 | `DelayMs(10)` | 9~11.5 ms |
| 4 | 软件定时器 | 不提前、到点触发 |
| 5 | `GetDeltaT` | 约 2 ms |
| 6 | 与 1 kHz PWM 定时器互校 | 100 ms 内约 100 次回绕 |
| 7/8 | LED GPIO 亮灭、亮度百分比 | 低电平点亮 |
| 9 | KEY 状态机 | 按下/释放状态正确 |
| 10 | EXTI 硬件路径（LED_BLE PA4） | 两次边沿回调 2 次 |
| 11 | EXTI 直接分发 | 回调 1 次 |
| 12/13 | LED PWM 占空比 | CCV 与亮度一致 |
| 14/15/16 | 无源蜂鸣器 ARR/占空比/频率 | 4 kHz ±1% |
| 17 | 有源蜂鸣器（借用 PA12） | 电平翻转正确 |
| 18/19 | UART_COMM 轮询/中断发送 | 完成且总线空闲 |
| 20/21 | UART_BLE DMA 发送/接收挂起 | DMA 通道正确启停 |
| 22/23 | SPI 阻塞收发 | 返回 Ok |
| IMU | 初始化 + WHO_AM_I + 采样 | `0x67`，帧数持续增长 |

## 当前状态

- [x] 新板引脚重配（电机/QEI/IMU）
- [x] SysConfig 重新生成，0 error
- [x] 工程裁剪为纯自检固件，编译链接通过
- [x] 文档按硬件测试重写
- [x] 2026-12-18 首次上电：时钟改内部 SYSOSC（新板未焊 8 MHz 晶振）、UART RX 加上拉后，自动自检 1~23 全 PASS、IMU 正常（`WHO_AM_I=0x67`，131 帧/500ms），详见 [hardware-test.md](tasks/hardware-test.md)
- [x] 蜂鸣器 PA3 实际发声验证（老版本 MIDI 驱动播放提示音，人工听音通过）
- [x] PA1 输出异常排查与绕行：AIN1 改到 PA16，PA1/PB19 悬空；PA16→PA1 飞线已验通
- [x] 电机方向、PWM 通道、慢衰减实测：AT8236 改用 IN1/IN2 原生 PWM 慢衰减，A/B 20%/50%/100% 正反转与编码器计数/方向正常（见 [hardware-test.md](tasks/hardware-test.md)）
- [x] 编码器计数方向实测：E1↔motor_a、E2↔motor_b，正转计数增加、反转减少
- [x] PID 速度环定速实测（10 ms 周期，±10 rad/s 均稳定，误差 <0.4%）；修正 `alg_pid.h` out_max/i_out_max 传参顺序
- [x] USB 串口（UART3 + CH340 → PC `/dev/ttyUSB0`）115200 回显测试通过（2026-12-19，120 帧连续流，0 错 0 丢，详见 [hardware-test.md](tasks/hardware-test.md)）
- [ ] EEPROM / ADC / 巡线手动测试
- [ ] 其余引脚级人工确认（5 个 LED 目视、KEY1 实际按键等）
- [ ] UART_COMM 外接/回环、UART_BLE 真实收发与 420000（本轮只测 USB 串口，未测）
- [ ] B 路编码器高速/部分工况下仍有少量非法跳变，待示波器/外部上拉验证

## 已知问题与风险

1. **PA1 输出不可用（新板复现旧板问题）**：DOUT 拉高、开内部上拉后 DIN 仍读回 0，输入通路正常。AIN1 已改到 **PA16**（封装第 9 脚），需飞线到驱动板 AIN1；PA1、PB19 已设为无上下拉输入；PA16→PA1 飞线已验证可正常读数。
2. **新板未焊 8 MHz HFXT**：时钟改为内部 `SYSOSC 32 MHz → SYSPLL ×10/÷2=160 MHz → CLK2X 320 MHz÷4 = 80 MHz MCLK`（ULPCLK 40 MHz），关闭 HFXT、PA5/PA6 不配置；ADC 采样时钟改为 SYSOSC。
3. **UART RX 悬空导致 BUSY 卡死**：`UART3/UART_COMM/UART_BLE` 的 RX（PB13/PA22/PB7）开了内部上拉，否则阻塞发送会永远等待 `STAT.BUSY` 清零。
4. **自检用例 9 会留下 LED_COMM(PB21) 常亮**：用例借用 PB21 做按键模拟，结束时停在低电平；待修（结束时恢复高电平/调用 `led_comm.Off()`）。
5. **AT8236 使用 IN1/IN2 原生 PWM 慢衰减**：驱动板无独立 PWM 脚，PB0/PB1 未接驱动芯片；`dev::At8236` 改为 IN1、IN2 各接一个 PWM 通道（正转 IN1 恒高、IN2 高占比 `1-duty`；反转 IN2 恒高、IN1 高占比 `1-|duty|`；滑行两路低、刹车两路高）。
6. **PB20 是 4 线 SPI 的占位硬件 CS**：SysConfig MOTO4 强制要求硬件 CS，实际片选仍是 PA12 软件控制，PB20 不要再作他用。
7. **IMU 上电可能处于 3 线模式**：初始化顺序为软复位 → 盲写 `DEVICE_CONFIG=0x04` 切 4 线 → 读 WHO_AM_I。
8. **编码器方向/对应关系已确认**：E1↔motor_a、E2↔motor_b，`SetDuty > 0` 计数递增、`SetDuty < 0` 递减，`kALeading` 为正正确。
9. **自检项 10 测试脚为 LED_BLE(PA4)**：GROUP1 ISR 当前只分发 GPIOA；测试会重设 GPIOA 边沿极性（PA4 + QEI 四脚 PA2/PA31/PA30/PA29）。
10. **驱动自检不覆盖**：EEPROM、ADC、巡线、LED 其余 4 颗目视、KEY1 实际按键、UART 波形/蓝牙等，需要按 [hardware-test.md](tasks/hardware-test.md) 手动验证。
11. **首轮烧录**：空片进 BSL 会报 `No AHB-AP / Boot diagnostic 0x0004110A`，需用重试烧录 + 断电重上电抢启动窗口；Flash 写好后再烧录可直连。
12. **B 路编码器部分工况仍有少量非法跳变**：20% 正转、100% 正/反转 `error_count` 增加；且 B 运行时 A 编码器静止也跳增，疑 B 电机 EMI/共地，待示波器 + 外部上拉验证。
13. **`drv_systick` 长延时时间基少算**：`SysTick_DelayMs` 恰好 100 ms 分段不累加时间戳（实际延时正确），待修。
14. **`alg_pid.h` 参数顺序 bug 已修**：`Pid::Init(PidParameters)` 原先 `out_max`/`i_out_max` 对调，`../main_control` 同文件仍需同步。

## 下一步

1. 修用例 9 的 LED_COMM 常亮问题，并重烧复测。
2. 处理 B 编码器非法跳变：示波器看 PA30/PA29 边沿，编码器 A/B 加 2.2~4.7 kΩ 外部上拉（必要时 1 kΩ+1 nF RC），重测 `test_motor`。
3. 修 `drv_systick` 长延时边界，复测 `motor_test_elapsed_ms ≈ 1500`。
4. 目视 5 个 LED、实测 KEY1、抓 UART_COMM `TEST` 波形、验证 UART3 CH340 与蓝牙链路。
5. 补测 EEPROM(I2C PA10/PA11)、ADC(PA27)、巡线 6 路。
6. 把本文档记录的问题与同步项同步到 `../main_control` 的 syscfg 与 BSP/dev_motor/alg_pid 代码（见其 `docs/tasks/hardware-bringup.md`）。

## 文档索引

- [bringup-2026-12-18.md](tasks/bringup-2026-12-18.md)：2026-12-18 新板 bring-up 完整记录与交接（步骤、问题、解决、结果、状态）
- [board-config.md](tasks/board-config.md)：新板引脚、时钟、SysConfig 约束
- [driver-device.md](tasks/driver-device.md)：驱动/设备层接口与自检映射
- [hardware-test.md](tasks/hardware-test.md)：硬件测试清单与步骤
- [serial-tool.md](tasks/serial-tool.md)：UART / 蓝牙测试脚本用法
- [uart-test-requirements.md](tasks/uart-test-requirements.md)：串口测试任务书（待执行）
