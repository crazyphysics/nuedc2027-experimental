# 硬件测试清单

## 安全准备

- **架空车轮**：自检会初始化电机并输出 PWM。
- 电机电源建议限流（如 1 A）并准备急停断电。
- 蜂鸣器测试会有 audible 声音；UART 测试会占用调试口。

## 测试环境

| 项目 | 要求 |
|---|---|
| 调试器 | J-Link，SWDIO=PA19 / SWCLK=PA20 |
| 串口 | UART3 板载 CH340（USB）；UART_COMM 右上 GH1.25-4P |
| 蓝牙 | JDY-31/HC-05 类 SPP 模块，接 UART_BLE（PB6/PB7） |
| 电源 | 3.3 V 逻辑；电机 VM 按驱动板要求 |
| 工具 | J-Link 读内存、示波器/逻辑分析仪、杜邦线（回环） |

## 第一步：烧录与读取自动结果

```bash
./syscfg-gen.sh
cmake --preset tiarmclang
cmake --build build
jlink-flash -d MSPM0G3507 -f build/my_board.elf
```

用 J-Link 读取：

```text
drv_test_done, drv_test_count, drv_test_fail
drv_test_id[], drv_test_result[], drv_test_actual[], drv_test_expected[]
icm_test_done, icm_init_ready, icm_init_status, icm_init_ms
icm_who_value, icm_data_count
icm_ax, icm_ay, icm_az, icm_gx, icm_gy, icm_gz, icm_temp_mc
```

判定：

- `drv_test_fail == 0`
- `icm_init_ready == 1` 且 `icm_who_value == 0x67`
- `icm_data_count` 明显大于 0（500 ms、100 Hz 时约 50 帧）

失败项按 `drv_test_id[]` 对照 [progress.md](../progress.md) 的自检项表。

## 第二步：人工确认项

### 1. 电源与时钟

- 3.3 V 稳定；复位后串口能输出。
- 新板 8 MHz 晶振焊盘未焊，当前固件已改用内部 SYSOSC + SYSPLL（MCLK 80 MHz），不依赖 HFXT。

### 2. LED

| LED | 引脚 | 预期 |
|---|---|---|
| LED_COMM | PB21 | 低电平点亮 |
| LED_BLE | PA4 | 低电平点亮 |
| LED_PWR_1 | PB9 | 低电平点亮 |
| LED_PWR_2/3 | PB10/PB11 | 低电平点亮 |

自检 7/8 覆盖 LED_COMM；其余用万用表或临时拉低引脚确认。

### 3. 按键

- KEY1=PA17，默认上拉，按下接地。
- 自检 9 会自动走状态机；也可以按住 KEY1 上电观察。

### 4. 蜂鸣器

- 无源蜂鸣器 PA3（TIMG7 CH0），自检 14~16 会输出 4 kHz。
- 听到持续/间歇蜂鸣即通过；无声查 PA3 焊接与 TIMG7 输出。

### 5. UART3（板载 CH340）

- 接 USB，115200 8N1。
- 自检 18/19 使用 UART_COMM 而非 UART3；UART3 可用 `serial_tool/serial_tool.py --port /dev/ttyUSB0` 观察。
- 若要验证收发闭环：短接 UART3 TX/RX（PB12/PB13）后发送任意字节，应原样收到。

### 6. UART_COMM（PA21/PA22）

- 自检 18/19 会发送 `TEST`；用 USB-TTL 或另一块板在 PA21 上观察波形。
- 回环测试：短接 PA21/PA22，自检发送后应能收到相同字节。
- **注意**：测试固件不解析协议帧，`serial_tool` 的 ControlCommand/LedTest 菜单在本工程无效。

### 7. UART_BLE（PB6/PB7）

- 自检 20/21 只验证 DMA 通道启停，不验证蓝牙链路。
- 接 JDY-31：
  ```bash
  btserial -d jdy31 bind
  btserial -d jdy31 test
  ```
  用 `serial_tool.py --port /dev/rfcomm1` 发原始字节，手机/上位机应收到。
- 注意 TX/RX 交叉，模块电平 3.3 V。

### 8. SPI / IMU

- SPI 4 线：SCK=PB16、MOSI=PB15、MISO=PB14、CS=PA12。
- 自检 22/23 只验证 SPI 外设阻塞收发状态；IMU 自检验证 WHO_AM_I 与数据。
- 若 `icm_who_value != 0x67`：
  1. 查 PA12 片选时序（应为整笔事务低电平）；
  2. 查 MISO 是否接到模块 SDO；
  3. 确认器件已从 3 线切到 4 线（初始化先盲写 `DEVICE_CONFIG=0x04`）；
  4. 用示波器看 8 MHz SCK 与 MOSI。
- 若数据帧数为 0：查 `PWR_MGMT0` 写入后 60 ms 等待、量程配置。

### 9. 电机与编码器（已实测定时测试，见文末 2026-12-18 第二批）

AT8236 无独立 PWM 脚，IN1/IN2 直接作为 PWM 输入（慢衰减）；PB0/PB1 未接驱动芯片。

1. **PWM 输出**：AIN1=PA16(TIMA1 C1)、AIN2=PA28(TIMA1 C0)、BIN1=PB24(TIMG12 C1)、BIN2=PA23(TIMG8 C0)，均 1 kHz。
2. **驱动**：`dev::At8236` 按慢衰减设置 IN1/IN2 占空比；`User/Driver/test/test_motor.cpp` 提供固件定时测试命令。
3. **编码器**：E1↔motor_a、E2↔motor_b；正转计数增加、反转减少（`kALeading` 为正符合）。
4. **安全**：确认方向与编码器计数一致后再进闭环，避免正反馈疯车。

### 10. EEPROM / ADC / 巡线

- EEPROM：PA10/PA11，I2C0 400 kHz，内部上拉；读器件地址 0x50 的 WHO 类寄存器或写入回读。
- ADC：PA27 电源分压（1/11），采样值应随输入电压线性变化。
- 巡线：PA24/PA25/PA26/PB27/PB26/PB25 六路输入，遮挡传感器观察电平变化。

## 结果记录模板

```text
日期:
板号:
固件: build/my_board.elf (sha/日期)

drv_test_count = __, drv_test_fail = __
失败项: id=__ actual=__ expected=__
icm_init_ready = __, who = 0x__, data_count = __

电机 A 方向: 正/反/不动
电机 B 方向: 正/反/不动
编码器 E1/E2: 正常/反向/无计数
其他: __________
```

## 通过标准

- 自动自检 1~23 全部 PASS（或明确记录 SKIP 项）。
- IMU WHO_AM_I=0x67，采样帧数正常。
- 电机方向、PWM、慢衰减、编码器方向与车体定义一致。
- EEPROM/ADC/巡线按需通过。

---

## 2026-12-18 实测记录

### 环境与烧录

- J-Link SWD 4000 kHz，`VTref = 3.303 V`；电机驱动板未插。
- 新板首次烧录为空片，出现 `No AHB-AP / Boot diagnostic = 0x0004110A`；
  用重试烧录 + 断电重上电抢启动窗口后成功，之后直接 `jlink-flash` 可连。
- 测试固件：内部时钟 + UART RX 上拉 + EXTI 用例改 PA4 + 蜂鸣器提示音。

### 自动自检结果

- `drv_test_count = 23`，`drv_test_done = 1`，`drv_test_fail = 0`。
- IMU：`icm_init_ready = 1`，初始化 64 ms，`icm_who_value = 0x67`，
  500 ms 采样 131 帧（2 ms 轮询），加速度约 (-1.58, 1.70, 9.96) m/s²，
  角速度约 (-0.09, 0.09, -0.08) rad/s，温度约 20.5 °C。
- 蜂鸣器提示音（`dev::Midi` + `music::g_music_success`，150 BPM，约 1 s）
  人工听音确认发声正常。

### 本轮问题与解决策略

| 现象 | 原因 | 解决 |
|---|---|---|
| 未焊 8 MHz 晶振时固件无法起振 | `pinout.md` 晶振焊盘未焊，SysConfig 仍用 HFXT | 改内部 `SYSOSC 32 MHz → SYSPLL(×10/÷2=160 MHz) → CLK2X 320/÷4=80 MHz`；关闭 HFXT、PA5/PA6 不配置；ADC 采样时钟改 SYSOSC |
| 自检卡在用例 18（UART_COMM 阻塞发送） | RX(PA22) 悬空读 0，UART 视为持续起始位，`STAT.BUSY` 一直为 1 | `UART3/UART_COMM/UART_BLE` 的 RX（PB13/PA22/PB7）在 SysConfig 开内部上拉 |
| 用例 10 失败（EXTI 硬件路径回调 0 次） | `GROUP1_IRQHandler` 只分发 GPIOA，而测试脚是 GPIOB 的 PB21 | 用例 10/11 改用 GPIOA 的 LED_BLE(PA4)，打开输入缓冲，保留 QEI 极性配置 |
| PA1 作 AIN1 输出拉不高（新板复现旧板） | DOUT 写 1、开内部上拉后 DIN 仍读 0；PA28/PB24/PA23 正常；PA1 输入通路正常 | AIN1 改到 PA16（第 9 脚，GPIOA.16，PINCM38）；PA1、PB19 设为无上下拉输入；飞线 PA16→PA1 后驱动 PA16 读 PA1 电平正常 |
| LED_COMM(PB21) 自检后常亮 | 用例 9 借用 PB21 模拟按键，结束时停在低电平 | 待修：用例结束恢复高电平/调用 `led_comm.Off()` |
| EXTI 需求变化时曾试过 PB19 | 用户明确不使用 PB19 | 最终 AIN1 使用 PA16；PB19 列为保留悬空输入 |

### 引脚级 J-Link 抽查结果

- PA28(AIN2)、PB24(BIN1)、PA23(BIN2)：DOUT 置 1/0 时 DIN 对应位读回 1/0，正常。
- PA16(AIN1)：DOUT 置 1/0 时 DIN 对应位读回 1/0，正常；飞线后 PA1 输入读回与 PA16 同步。
- PA1、PB19：均配置为 `INPUT + NONE`，`PINCM = 0x40081`。

### 尚未实测（下一阶段）

- 电机驱动板接入后的 A/B 转向、PWM 通道 PB0/PB1、AT8236 慢衰减。
- QEI 四脚（PA2/PA31/PA30/PA29）计数与方向。
- 5 个 LED 目视、KEY1(PA17) 实际按键、UART_COMM/UART3 波形与蓝牙链路。
- EEPROM(I2C PA10/PA11)、ADC(PA27)、巡线 6 路（PA24/PA25/PA26/PB27/PB26/PB25）。

---

## 2026-12-18 第二批：电机 / 编码器

### 关键更正：AT8236 没有独立 PWM 脚

- 驱动板上 PB0/PB1（PWM2/PWM1）**没有接到 AT8236**；AT8236 只有 IN1/IN2 两个输入，
  方向与变速都直接通过 IN1/IN2 的 PWM 实现（数据手册“功能逻辑表”）。
- 原 `dev::At8236`（IN1/IN2 静态方向 + 独立 PWM）会导致只要方向脚为高就以 100% 全速转，
  PB0/PB1 的占空比完全不起作用。
- 解决（commit `6476855`）：
  - SysConfig：电机 A `AIN1=PA16 → TIMA1 C1`、`AIN2=PA28 → TIMA1 C0`；
    电机 B `BIN1=PB24 → TIMG12 C1`、`BIN2=PA23 → TIMG8 C0`；均为 1 kHz；
    PB0/PB1 不再配置；LED PWM 自检用例 12/13 改借 TIMG7（按实际 LOAD 动态判定）。
  - `dev::At8236` 改为 IN1/IN2 各接一个 PWM 通道，慢衰减：
    正转 IN1 恒高、IN2 高占比 `1-duty`；反转 IN2 恒高、IN1 高占比 `1-|duty|`；
    滑行两路恒低；刹车两路恒高。
  - `User/Bsp/bsp.cpp/.h` 构造与注释同步更新。

### 编码器非法跳变处理

- 已提交 `31428aa`：编码器回调改为一次读取 `GPIO_QEI_PORT->DIN31_0` 原子采样，
  A/B 为同一时刻值；`dev_qei.h` 对 `prev^curr == 3` 的非法跳变丢弃计数并累加 `error_count_`。
- 试验过 20 µs / 50 µs 最小边沿间隔软件去抖（未提交）：20 µs 错误率不变，50 µs 更差，已回退。
- 原因排查：不是中断频率过高（A 路同速度无错误），更可能是 B 路信号边沿质量/走线干扰；
  此外用 J-Link 在电机转动中 `halt` 会造成漏计边沿的伪非法跳变。

### 干净的固件定时测试（`User/Driver/test/test_motor.cpp`）

- 固件自己执行：coast → 记录编码器初值 → 驱动 1.5 s → coast → 记录终值；
  J-Link 只写 `motor_test_cmd`(1~12) 并等待完成，不在转动中 halt。
- 结果（1.5 s 计数变化 / 折算 counts/s；`error_count` 增量含用例间滑行阶段）：

| 用例 | 计数变化 | 速度 (counts/s) | error_count 增量 |
|---|---|---|---|
| A 正转 20% | +2332 | 1555 | 0 |
| A 反转 20% | -2348 | -1565 | 0 |
| A 正转 50% | +6263 | 4175 | 0 |
| A 反转 50% | -6235 | -4157 | 0 |
| A 正转 100% | +12528 | 8352 | 0 |
| A 反转 100% | -12318 | -8212 | 0（期间滑行阶段 +1，疑 halt 伪计数） |
| B 正转 20% | +2168 | 1445 | +33 |
| B 反转 20% | -2258 | -1505 | 0 |
| B 正转 50% | +5931 | 3954 | 0 |
| B 反转 50% | -5913 | -3942 | 0 |
| B 正转 100% | +10870 | 7247 | +21 |
| B 反转 100% | -10660 | -7107 | +29 |

- 结论：A/B 方向全部正确，转速随占空比近似线性且正反转对称；A 路 `error_count` 驱动中均为 0。
- B 路个别工况（20% 正转、100% 正/反转）仍有少量非法跳变；且 B 20% 正转阶段 A 编码器静止时
  `error_count` 也跳增 31 → 怀疑 B 电机运行时对编码器线存在干扰/共地问题。
- 待办：示波器看 PA30(E2A)/PA29(E2B) 边沿质量；在编码器 A/B 加 2.2~4.7 kΩ 外部上拉
  （必要时 1 kΩ + 1 nF RC）；确认共地与走线远离电机电源线。

### 顺带发现

- `drv_systick` 的 `SysTick_DelayMs` 在恰好 100 ms 分段调用 `SysTick_DelayUs(100000)` 时走短延时快路径
  不累加时间基，导致 `SysTick_GetCurrentTimeMs()` 在长延时后少算时间（`test_motor.cpp` 的
  `motor_test_elapsed_ms` 读到约 32 ms 而非 1500 ms，实际延时本身正确）。[待修]

### 方向确认与 PID 定速测试

- **方向确认**：`SetDuty > 0` 时 `encoder_e1/e2` 计数递增，`SetDuty < 0` 时递减 →
  电机方向与编码器自增方向一致；E1↔motor_a、E2↔motor_b，`kALeading` 为正正确。
- **修复 `alg_pid.h`**：`Pid::Init(const PidParameters&)` 原来把 `param.i_out_max` 和 `param.out_max`
  传反了，已按 `Init(k_p,..., out_max, i_out_max, ...)` 顺序修正。
- **PID 定速测试**（`test_motor.cpp`：A 路，`MotorSpeedController`，10 ms 控制周期，2 s，
  编码器 `SetCountsPerRev(1560)`=13 线×4×30，参数 `Kp=0.03, Ki=0.15, out_max=0.5, i_out_max=0.4`）：
  - 正转目标 +10 rad/s：100 ms 达 6.44 rad/s，约 0.75 s 达 9.67 rad/s，
    最后 0.5 s 平均 +9.96 rad/s（误差约 0.36%），最大 +10.07 rad/s（超调 0.7%），输出占空比约 0.286。
  - 反转目标 -10 rad/s：最后 0.5 s 平均 -9.97 rad/s（误差约 0.28%），终值 -10.07 rad/s，
    过程最大 |10.47| rad/s（约 4.7% 超调），输出占空比约 -0.285。
  - 稳态 ±0.4 rad/s 的跳变来自 10 ms 采样下 1 个编码器计数的量化（1 count/10 ms ≈ 0.40 rad/s），
    不是控制振荡。
- **结论**：PID 定速闭环方向正确、可稳定收敛；正反转基本对称。

---

## 2026-12-19 USB 串口（UART3 + CH340）回显测试

- **范围**：本轮只测 USB 串口；UART_COMM 外接/回环、UART_BLE 115200/420000 暂不测。
- **固件**：新增 `User/Driver/test/test_uart.cpp`（`TaskLoop` 弱符号调用 `UartTestLoop()`）：
  - J-Link 写 `uart_test_cmd = 1`：`SYSCFG_DL_UART3_init()` 后打开 UART3 中断接收
    （回调每字节进 512 字节环形缓冲），主循环用中断发送 `TransmitAdd` 回发；
  - 写 `uart_test_cmd = 9`：停止接收/回调并恢复 UART3 默认配置；
  - 计数：`uart_test_active/rx_bytes/tx_bytes/overflow`。
- **PC 脚本**：`serial_tool/uart_test.py`
  - 参数：`--port /dev/ttyUSB0 --baud 115200 --frames 100`；
  - 用例：1/4/16/64/128 字节 × 全 0 / 全 FF / 递增 / 随机（20 帧，每帧等回显比对）；
    连续 100 帧 × 16 字节递增拼成一条字节流，整体比对。
- **实测**（2026-12-19，`/dev/ttyUSB0` CH340，115200 8N1）：
  ```
  [ OK ] 20 帧单帧用例全部一致
  [ OK ] burst 100 frames x 16 bytes
  port=/dev/ttyUSB0 baud=115200 frames=120 ok=120 timeouts=0 mismatch_bytes=0 rx_bytes=2452
  RESULT: PASS
  ```
  固件计数：`uart_test_rx_bytes=2452`、`uart_test_tx_bytes=2452`、`uart_test_overflow=0`。
- **结论**：UART3 ↔ CH340 ↔ PC 双向链路、中断接收/中断发送、连续流无丢字节通过。
- 使用说明见 `serial_tool/README.md`；完整测试报告见 `User/Driver/test/report.md`。
