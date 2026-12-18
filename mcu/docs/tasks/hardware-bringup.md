# 任务：新板硬件 bring-up 同步（来自 main_control_test）

> 来源：2026-12-18 在测试工程 `../main_control_test` 的新板首次上电与硬件实测。
> 完整测试步骤、时间线与逐项结果见测试工程 `docs/tasks/bringup-2026-12-18.md`。
> 状态：**本工程源码尚未修改**（仅文档已提交：`a646423`、`355fabf`），本文件记录待同步的问题、现象、解决策略与验证方法。

## 目标与完成判定

把测试工程已验证的板级修改同步到 `main_control`，使整车固件能在新板（未焊 8 MHz 晶振、PA1 输出不可用）上正常启动和运行。

完成判定：

```bash
./syscfg-gen.sh        # 0 error
cmake --preset tiarmclang
cmake --build build
```

- 上电后不卡在时钟初始化，蓝牙/串口/底盘任务正常运行；
- 电机 A/B 方向脚改为定时器 PWM 输出（PA16/PA28/TIMA1、PB24/TIMG12、PA23/TIMG8），`dev::At8236` 为 IN1/IN2 原生 PWM 模型；
- `GPIO_MOTOR` 删除，PA1/PB19 悬空输入；
- 三个 UART 的 RX 引脚内部上拉；
- `alg_pid.h` 参数顺序修正；`bsp.cpp/.h` 注释与构造更新。

## 文件所有权

- 可修改：`my_board.syscfg`、`Core/` 生成物、`User/Bsp/bsp.cpp`、`User/Bsp/bsp.h`、`User/Driver/test/test_driver.cpp`、相关文档。
- 只读依赖：`pinout.md`、`User/Device/dev_motor.*`、`User/Driver/drv_uart.*`。

## 待同步问题清单

### 1. 时钟：HFXT → 内部 SYSOSC（阻塞级）

- **现象**：新板 8 MHz 晶振（PA5/PA6）焊盘未焊；`main_control` 仍配置 `HFCLKSource=HFXT`、`HFXTStartup=200`，固件会在 `DL_SYSCTL_setHFCLKSourceHFXTParams()` 卡死，上电无输出。
- **测试工程已用方案**（`../main_control_test/my_board.syscfg`）：
  - `SYSCTL.forceDefaultClkConfig = true`、`SYSCTL.clockTreeEn = true`，**删除** `SYSCTL.useHFCLK_Manual` 与 `SYSCTL.HFCLKSource`（`HFCLKSource` 只允许 `HFXT`/`HFCLK_IN`，不能填 `SYSOSC`）。
  - 删除/注释 `pinFunction4`（HFXT，PA5/PA6）整段。
  - `PLL_PDIV = 2`、`PLL_QDIV = 10`、`PLL_CLK2X_DIV = 4`、`UDIV = 2`：
    `SYSOSC 32 MHz × 10 / 2 = 160 MHz → CLK2X 320 MHz / 4 = MCLK 80 MHz`，ULPCLK 40 MHz；主频不变，UART/定时器分频无需调整。
  - `SYSPLLMUX.inputSelect = "SYSPLLMUX_SYSOSC"`（原为 `zSYSPLLMUX_HFCLK`）。
  - 删除 `EXHFMUX = EXHFMUX_XTAL`（无 HFXT）。
  - 生成代码应包含：`DL_SYSCTL_disableHFXT()`、`DL_SYSCTL_configSYSPLL()`（`sysPLLRef = DL_SYSCTL_SYSPLL_REF_SYSOSC`、`qDiv = 9`、`pDiv = 2`）、`CPUCLK_FREQ = 80000000`。
- **ADC 时钟**：`ADC_PWR.sampClkSrc` 由 `DL_ADC12_CLOCK_HFCLK` 改为 `DL_ADC12_CLOCK_SYSOSC`（HFCLK 已无源）。
- **备选**：后续若补焊 8 MHz 晶振，可改回 HFXT，但 `HFXTStartup` 不得低于约 80；当前新板按未焊处理。

### 2. UART RX 引脚必须开内部上拉（阻塞级）

- **现象**：`UART3/UART_COMM/UART_BLE` 的 RX（PB13 / PA22 / PB7）无外部驱动时悬空读 0；UART 把持续低电平当作起始位/break，`UART STAT.BUSY` 恒为 1，任何等待 BUSY 清零的阻塞发送（`DL_UART_transmitDataBlocking`）永久卡死。
- **测试工程已用方案**：在 `my_board.syscfg` 对三个 UART 实例的 `rxPinConfig` 同时设置：

  ```js
  UARTx.rxPinConfig.enableConfig     = true;
  UARTx.rxPinConfig.internalResistor = "PULL_UP";
  ```

  对应 `UART1`(UART3 PB13)、`UART2`(UART_COMM PA22)、`UART3`(UART_BLE PB7)。
- **验证**：烧录后 PA22 空闲为高；`UART_COMM` 轮询/中断发送用例 `drv_test` 18/19 PASS；`STAT.BUSY` 不再卡死。

### 3. PA1 输出不可用，AIN1 改到 PA16（阻塞级）

- **现象**：新板 PA1 与旧板相同——`DOUT` 写 1、打开输入缓冲、开内部上拉后 `DIN` 仍读回 0；PA28/PB24/PA23 输出正常；PA1 输入通路正常（飞线后能正确读到 PA16 电平）。
- **测试工程已用方案**：
  - `GPIO_MOTOR` AIN1 从 `PA1` 改为 **`PA16`**（GPIOA.16，封装第 9 脚，`IOMUX_PINCM38`）；两处都要改：
    - `GPIO3.associatedPins[0].assignedPin = "16"`、`assignedPort = "PORTA"`；
    - `GPIO3.associatedPins[0].pin.$assign = "PA16"`。
  - **PA1 与 PB19** 加入 `GPIO_RESERVED`：`direction = "INPUT"`、`internalResistor = "NONE"`，并各加 `.pin.$assign`。
  - 硬件飞线：PA16 → 电机驱动板 AIN1 输入（原 PA1 网络）；PA1 输入实测可跟随 PA16。
  - 同步修改 `User/Bsp/bsp.cpp` / `bsp.h` 注释里 `motor_a: AIN1 = PA1` 为 PA16。
- **注意**：`dev::At8236 motor_a(GPIO_MOTOR_AIN1_PORT, GPIO_MOTOR_AIN1_PIN, ...)` 使用生成宏，无需改 C++ 逻辑，只需重新生成 `Core/`。

### 4. EXTI 自检用例与 LED_COMM 常亮（建议同步，非阻塞）

- `test_driver.cpp` 用例 10/11 原用 PB21（GPIOB），但 `GROUP1_IRQHandler` 只调用 `Drv_Exti_HandlePending(GPIOA)`，硬件路径回调为 0；测试工程已改用 GPIOA 的 **LED_BLE(PA4)**，并先 `IOMUX->SECCFG.PINCM[GPIO_LEDS_LED_BLE_IOMUX] |= IOMUX_PINCM_INENA_ENABLE`、保留 QEI 四脚极性。
- 用例 9（KEY 状态机）借用了 LED_COMM(PB21)，末尾停在低电平导致 LED 常亮；修复办法：用例结束调用 `led_comm.Off()` 或 `DL_GPIO_setPins(GPIOB, GPIO_LEDS_LED_COMM_PIN)`。
- 测试工程已把老版本 `dev_midi.cpp` / `dev_music.cpp` 接入编译并用 `dev::Midi` 播放 `music::g_music_success` 验证蜂鸣器发声（1 s 提示音）；本工程已编译这两个文件但未实例化，可按 `midi-music.md` 后续处理。

### 5. AT8236 电机控制改为 IN1/IN2 原生 PWM（阻塞级，实测发现）

- **现象**：驱动板上的 PB0/PB1（PWM2/PWM1）没有接到 AT8236；AT8236 只有 IN1/IN2，
  方向与调速都通过 IN1/IN2 的 PWM 实现。原 `dev::At8236` 把 IN1/IN2 当静态方向、PB0/PB1 当调速 PWM，
  会导致方向脚为高时电机直接 100% 全速，占空比完全不起作用。
- **测试工程已用方案**（commit `6476855`，`../main_control_test`）：
  - `my_board.syscfg`：
    - `PWM_MOTOR`（TIMA1，1 kHz）：C0 → `PA28`（AIN2，`TIMA1_CCP0`），C1 → `PA16`（AIN1，`TIMA1_CCP1`）；
    - 新增 `PWM_MOTOR_B1`：`TIMG12_CCP1 = PB24`（BIN1），32 位定时器无 prescale/shadow，`clockDivider=8`、`timerCount=10000` → 1 kHz；
    - 新增 `PWM_MOTOR_B2`：`TIMG8_CCP0 = PA23`（BIN2），`clockDivider=8`、`clockPrescale=5`、`timerCount=1000` → 1 kHz；
    - 删除原 `GPIO_MOTOR` 组（AIN1/AIN2/BIN1/BIN2 均改为 PWM 输出），PB0/PB1 不再配置。
  - `User/Device/dev_motor.h/.cpp`：`At8236Pins` 与 `At8236` 构造改为两个 PWM 通道
    `(GPTIMER_Regs *in1_timer, DL_TIMER_CC_INDEX in1_channel, GPTIMER_Regs *in2_timer, DL_TIMER_CC_INDEX in2_channel)`；
    慢衰减逻辑：
    - 正转（duty > 0）：IN1 恒高，IN2 高占比 `1 - duty`（低电平期间驱动）；
    - 反转（duty < 0）：IN2 恒高，IN1 高占比 `1 - |duty|`；
    - 滑行：IN1=IN2 恒低；刹车：IN1=IN2 恒高。
  - `User/Bsp/bsp.cpp`：`motor_a(PWM_MOTOR_INST, GPIO_PWM_MOTOR_C1_IDX, PWM_MOTOR_INST, GPIO_PWM_MOTOR_C0_IDX)`，
    `motor_b(PWM_MOTOR_B1_INST, GPIO_PWM_MOTOR_B1_C1_IDX, PWM_MOTOR_B2_INST, GPIO_PWM_MOTOR_B2_C0_IDX)`。
  - `User/Driver/test/test_driver.cpp` 用例 12/13（LED PWM）改借 `PWM_BUZZER_INST`/`GPIO_PWM_BUZZER_C0_IDX`，
    并按实际 LOAD 动态判定（BSP 初始化会把蜂鸣器 LOAD 改为 2 kHz 对应值）。
  - 同步修改 `User/Bsp/bsp.h` 注释。
- **实测结果**（`test_motor.cpp` 固件定时 1.5 s，J-Link 不在转动中 halt）：
  - A 路 20%/50%/100% 约 1555/4175/8352 counts/s，B 路约 1445/3954/7247 counts/s，
    正反转对称、方向正确；A 路驱动中 `error_count = 0`。
  - B 路 20% 正转、100% 正/反转仍有少量非法跳变（33 / 21 / 29 次），且 B 运行时 A 编码器静止也出现
    `error_count` 跳增 31 → 怀疑 B 电机对编码器线干扰/共地问题；待示波器 + 外部上拉（2.2~4.7 kΩ）验证。
- **附带改动**：`test_driver.cpp` 用例 10/11 测试脚改 GPIOA 的 LED_BLE(PA4)；用例 9 后 LED_COMM(PB21)
  常亮问题待修；`drv_systick` 长延时不累加时基导致时间戳少算，[待修]。
- **验证**：同步后 `./syscfg-gen.sh` 0 error、编译通过；新板上电自检 23/23 PASS，电机可调速、编码器可读写。

### 6. 修复 `alg_pid.h` 构造参数对调（阻塞级，同步）

- `User/Middleware/Algorithm/alg_pid.h` 的 `Pid::Init(const PidParameters &param)` 原实现：
  ```cpp
  Init(param.k_p, param.k_i, param.k_d, param.k_f,
       param.i_out_max, param.out_max, param.d_t, ...);
  ```
  而 `Init(k_p,k_i,k_d,k_f, out_max, i_out_max, d_t, ...)` 第 5、6 个参数是 `out_max`、`i_out_max`，
  导致输出限幅和积分限幅互换（若 `i_out_max=0` 会变成输出不限幅）。测试工程已改为
  `param.out_max, param.i_out_max`。
- 测试工程实测（A 路，10 ms 周期，`Kp=0.03, Ki=0.15, out_max=0.5, i_out_max=0.4`）：
  ±10 rad/s 目标均收敛，稳态误差 <0.4%，正反转对称。

### 7. 方向确认

- `SetDuty > 0` 时 `encoder_e1/e2` 计数递增，`SetDuty < 0` 时递减；E1↔motor_a、E2↔motor_b，`kALeading` 正确。

### 8. 编码器原子采样

- `User/Bsp/bsp.cpp` 的 `OnEncoderE1/E2` 与 `BspInit()` 改为一次读取 `GPIO_QEI_PORT->DIN31_0`，
  A/B 同一次采样（测试工程 commit `31428aa`）；`dev_qei.h` 非法跳变丢弃与 `error_count` 逻辑不变。
- 软件去抖（20/50 µs 最小边沿间隔）已试验无效/变差并回退，不要加入。

### 9. 自检 / 测试工具相关（按需同步）

- `User/Driver/test/test_driver.cpp`：
  - 用例 10/11 测试脚改 GPIOA 的 LED_BLE(PA4)，打开 `INENA`；保留 QEI 四脚极性配置；
  - 用例 12/13 因电机 PWM 挪走，改借 `PWM_BUZZER_INST`/`GPIO_PWM_BUZZER_C0_IDX`，按实际 LOAD 动态判定；
  - 末尾用 `dev::Midi` 播放 `g_music_success` 听音（若不需要可不带）。
  - 用例 9 结束前需恢复 LED_COMM(PB21) 为高电平（测试工程尚未修，建议同步时一并修）。
- `test_driver.cpp` 被 `main_control` 编译但 `DrvTestInit` 当前被注释；同步时注意其函数签名/宏与新 SysConfig 一致。
- 测试工程新增 `User/Driver/test/test_motor.cpp`（`motor_test_cmd` 1~12 定时驱动、`motor_pid_cmd/req_mr` PID 测试），
  `TaskLoop` 通过弱符号 `MotorTestLoop()` 调用；`main_control` 可按需移植或只保留文档参考。

### 10. 测试结论与仍待处理的问题（同步后仍需验证）

- 已验证（测试工程）：自动自检 23/23、IMU `WHO_AM_I=0x67`/131 帧、蜂鸣器听音、A/B 20/50/100% 正反转与编码器、
  PID ±10 rad/s 定速（稳态误差 <0.4%）。
- 尚未解决/需硬件处理：
  1. B 路编码器非法跳变：部分工况（20% 正转、100% 正/反转）`error_count` 增加，且 B 运行时 A 编码器静止也跳增；
     怀疑 B 电机 EMI/共地/信号边沿质量。建议示波器看 PA30/PA29，编码器 A/B 加 2.2~4.7 kΩ 外部上拉
     （必要时 1 kΩ+1 nF RC），并重测。
  2. `drv_systick` 的 `SysTick_DelayMs` 恰好 100 ms 分段不累加时间戳（实际延时正确），[待修]；
     若 `main_control` 有对应代码（`User/Driver/drv_systick.*`）需一并检查修复。
  3. PA1 输出不可用的硬件根因未明（PCB/焊盘）；当前靠 PA16 飞线绕行。
  4. 5 颗 LED 目视、KEY1 实际按键、UART_COMM/UART3 波形、UART3 CH340、蓝牙链路、EEPROM、ADC、巡线尚未实测。
  5. `main_control` 同步后仍需：PID 参数非零化与调参、机械参数实测、蓝牙链路验证等（见 `docs/progress.md` 下一步）。

### 11. 同步完成后验证清单

1. `./syscfg-gen.sh`：0 error，检查 `Core/Inc/ti_msp_dl_config.h`：
   - `CPUCLK_FREQ = 80000000`、无 `HFXT` 配置；
   - `PWM_MOTOR_INST` 引脚 PA28(C0)/PA16(C1)，`PWM_MOTOR_B1_INST=TIMG12` PB24(C1)，`PWM_MOTOR_B2_INST=TIMG8` PA23(C0)；
   - 无 `GPIO_MOTOR_*` 宏；UART RX 生成内部上拉。
2. `cmake --build build` 通过；全工程 grep `GPIO_MOTOR_`、旧 `At8236` 构造调用均已更新。
3. 烧录新板：上电不卡时钟，蓝牙/串口/底盘任务启动；电机正反转方向与编码器计数一致；
   架空车轮下给非零 PID，速度环收敛；确认 B 路编码器 `error_count` 情况。
4. 更新 `docs/progress.md` 中第 11~17 条已知问题为已解决/待验证状态。

## 已修改文件清单（本工程）

- 本次（2026-12-18）**未修改任何源码**；只新增/更新本文档与 `docs/progress.md`。

## 验证方法（同步代码后）

```bash
./syscfg-gen.sh
cmake --preset tiarmclang
cmake --build build
jlink-flash -d MSPM0G3507 -f build/my_board.elf
```

生成后检查：

- `Core/Inc/ti_msp_dl_config.h`：`CPUCLK_FREQ = 80000000`、`GPIO_MOTOR_AIN1_PORT = GPIOA`、`GPIO_MOTOR_AIN1_PIN = DL_GPIO_PIN_16`、`GPIO_MOTOR_AIN1_IOMUX = IOMUX_PINCM38`。
- `Core/Src/ti_msp_dl_config.c`：`gSYSPLLConfig.sysPLLRef = DL_SYSCTL_SYSPLL_REF_SYSOSC`、`qDiv = 9`、`pDiv = DL_SYSCTL_SYSPLL_PDIV_2`，无 `setHFCLKSourceHFXTParams`；UART RX 引脚初始化包含内部上拉。
- 上电后串口/蓝牙正常、底盘任务可运行；示波器/万用表确认 PA16 输出电平随方向控制变化。
