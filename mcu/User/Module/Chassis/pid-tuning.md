# 底盘速度环 PID 调参指南

> 本文记录 2026-12-19 在新板（12 V 供电、车轮架空）上对 `mod::Chassis` 双电机速度环的调参过程、调试接口、执行方式、验收标准与踩坑经验，供后续维护/调参参考。
>
> 相关代码：
> - `User/Module/Chassis/mod_chassis.h` / `mod_chassis.cpp`：差速运动学、速度环、调试模式与 `chassis_dbg_*` 变量
> - `User/Device/dev_motor.h` / `dev_motor.cpp`：`MotorSpeedController`、`Pid`
> - `../shared/Algorithm/alg_pid.h`：PID 实现与 `PidParameters`
> - `User/Interact/ita_robot.cpp`：`Robot::Init()` 中的 PID 参数、`kChassisMode`、UART3 调试命令行
> - `User/Interact/ita_robot.h`：调试命令行说明

---

## 1. 当前底盘控制结构与调参对象

`Robot::TimCalculatePeriodElapsedCallback()`（10 ms）调用 `chassis_.TimerUpdateCallback(dt_s)`：

1. 读取两路编码器速度 `GetSpeedRad()`（电机轴 rad/s，`counts_per_rev = encoder_lines * 4 = 52`）
2. 正/逆差速运动学换算线速度/角速度与左右轮目标
3. 左右各一个 `dev::MotorSpeedController`（内部 `alg::Pid`）输出 PID 量纲 `±16384`，再除以 `kPidOutputFullScale=16384` 换算为占空比 `-1 ~ 1`
4. `dev::At8236` 以 IN1/IN2 原生 PWM 慢衰减方式驱动电机

调参对象是单轮速度环 `MotorSpeedController` 的 `alg::PidParameters`。最终参数写在
`Robot::Init()` 的 `pid` 中（`k_p / k_i / k_d / out_max / i_out_max / dead_zone / d_first`）。

> **PID 输出量纲**：`±16384` 对应满占空比 `±1.0`（`MotorSpeedController::kPidOutputFullScale`）。
> 因此 `Kp` 的单位是 `16384 输出 / (rad/s)`：例如旧值 `Kp=0.001` 等价 `16.384`，
> `out_max=0.5` 等价 `8192`，`i_out_max=0.4` 等价 `6553.6`。
> 调整参数时整套数值都按此量纲给出。`GetOutput()` 对外仍返回换算后的占空比 `-1~1`。

### 1.1 单位与量化（非常重要）

- 速度单位：**电机轴 rad/s**（编码器计数递增为正）。
- 编码器 13 线 × 4 倍频 = **52 counts/rev**。
- 控制周期 10 ms，因此 **1 个计数 ≈ 2π / (52 × 0.01) ≈ 12.1 rad/s**。
  速度反馈本身就是 12.1 rad/s 一格的阶梯；目标 300 rad/s 时量化约 4%，目标 150 rad/s 时约 8%。
- 这会直接造成低速时的积分极限环（见 §7），评估稳态误差时要考虑这一点。

> 注意：`main_control_test/User/Driver/test/test_motor.cpp` 使用 `counts_per_rev = 1560`
> （13×4×减速比 30，即减速箱输出轴速度），其 `Kp=0.03, Ki=0.15` 与底盘模块的电机轴单位相差 30 倍。
> 两组参数不能直接照搬，需按单位折算（例如 `0.03/30 = 0.001`、`0.15/30 = 0.005`）。

---

## 2. 调参前准备与安全要求

1. **车轮必须架空**（或空载），避免飞车/堵转。
2. **12 V 电机电源已上电**，驱动板（AT8236）已插好；逻辑 3.3 V 正常。
3. J-Link 接 SWD（PA19/PA20），USB 串口（板载 CH340，UART3）接 PC。
4. PC 串口设备一般为 `/dev/ttyUSB0`，115200 8N1，用户需在 `dialout` 组。
5. 准备 `pyserial`：

   ```bash
   python3 -c "import serial; s=serial.Serial('/dev/ttyUSB0',115200,timeout=0.2); s.close(); print('ok')"
   ```

---

## 3. 进入调试模式

1. 将 `User/Interact/ita_robot.cpp` 中的模式常量改为 `kDebug`：

   ```cpp
   constexpr mod::Chassis::Mode kChassisMode = mod::Chassis::Mode::kDebug;
   ```

2. 编译烧录：

   ```bash
   ./syscfg-gen.sh          # 仅首次/改 syscfg 时需要
   cmake --preset tiarmclang
   cmake --build build
   jlink-flash -d MSPM0G3507 -f build/my_board.elf
   ```

3. 上电等待约 1.2 s（`Robot::Init()` 上电延时 + IMU 初始化）后再操作串口。
4. 调参完成后：
   - 把最终 PID 参数写回 `Robot::Init()`；
   - 将 `kChassisMode` 恢复为 `Mode::kNormal`；
   - 重新编译烧录。

### 3.1 Debug 模式行为

- `Chassis::SetTarget*()` 全部忽略（不接受 CRSF 遥控指令）。
- `Chassis::UpdateDebug()` 每个 10 ms 周期从 `chassis_dbg_*` 变量读取目标/PID/限幅，并写回遥测。
- **默认 `chassis_dbg_enable = 0`**：PID 输出强制 0、积分复位、电机滑行；必须显式 `E 1` 才输出。
- 调试回授直接使用编码器原始符号（`duty > 0` → 计数增加），不再乘
  `Mechanical::left/right_direction`，避免占位方向系数造成正反馈。
- 正常模式（`kNormal`）仍使用 `Mechanical` 的方向系数与差速运动学；其中
  `right_direction = -1` 目前是占位值，正式上路前需按实际电机/编码器安装方向确认。

---

## 4. 调试接口

### 4.1 UART3 串口命令行（推荐，流式遥测）

UART3（PB12/PB13，板载 CH340 → PC `/dev/ttyUSB0`），**115200 8N1**，ASCII 文本行，`\n` 结尾。

| 命令 | 含义 |
|---|---|
| `E 1` | 使能 PID 输出（开始闭环） |
| `E 0` | 停止 PID 输出：目标清零、复位积分、电机滑行 |
| `Z` | 同 `E 0`（急停/收尾） |
| `P kp ki kd` | 设置左右轮 PID 参数（两个电机共用同一组） |
| `D dead_zone` | 设置误差死区 rad/s（`0` 关闭） |
| `L out_max i_out_max` | 设置 PID 输出限幅 / 积分限幅（单位 ±16384 = 满占空比） |
| `T left right` | 设置左右电机目标角速度 rad/s（编码器递增为正） |
| `S ms` | 遥测周期 ms，`0` 关闭；建议 `20`（50 Hz） |
| `Q` | 立即回一帧遥测 |

遥测格式：

```text
D <now_l_mrad> <now_r_mrad> <out_l_milli> <out_r_milli>\r\n
```

- `now_*`：实测电机轴角速度，单位 mrad/s（除以 1000 得 rad/s）。
- `out_*`：PID 输出占空比，单位千分之一（除以 1000 得 -1~1）。
- 例如 `D 302100 0 289 0` = 左电机 302.1 rad/s，输出 0.289。

使用注意：

- 一次只发一行；命令间留 **30~50 ms** 间隔（`OnDebugUartRx` 在上一行未处理前会丢弃后续字节）。
- 单行缓冲 96 字节，超长会被截断。
- 建议流程：先 `P/D/L/T` 设置 → `S 20` 开遥测 → `E 1` 开始 → 采样 → `S 0`、`E 0` 停止。
- **`T 0 0` 单独不能让电机滑行**：若积分不为 0，输出仍会保持（例如积分停在 0.4 就一直输出 0.4）。
  停车必须用 `E 0` / `Z`（会复位积分并置输出为 0）。

### 4.2 J-Link/SWD 直接读写（兜底/自动化）

`mod_chassis.cpp` 中提供 `extern "C"` 全局变量，J-Link 可按符号地址直接读写（`nm build/my_board.elf` 查地址，或 ELF 加载符号）：

| 符号 | 读写 | 含义 |
|---|---|---|
| `chassis_dbg_enable` | R/W | `1`=PID 运行，`0`=停止+复位积分（滑行） |
| `chassis_dbg_target_left/right` | R/W | 电机轴目标角速度 rad/s（编码器递增为正） |
| `chassis_dbg_kp/ki/kd` | R/W | PID 参数 |
| `chassis_dbg_dead_zone` | R/W | 误差死区 rad/s |
| `chassis_dbg_out_max/i_out_max` | R/W | PID 输出限幅 / 积分限幅（±16384 = 满占空比） |
| `chassis_dbg_now_left/right` | R | 实测角速度 rad/s |
| `chassis_dbg_out_left/right` | R | PID 输出占空比 -1~1 |

JLinkExe 示例（地址以当前 ELF 的 `nm` 输出为准）：

```text
connect
w4 <chassis_dbg_enable地址>, 0x00000001
w4 <chassis_dbg_target_left地址>, 0x43AF0000   // 350.0 rad/s (IEEE754 float)
mem32 <chassis_dbg_now_left地址>, 1
q
```

优缺点：

- SWD 适合烧录、改少量参数、读快照；
- 每次启动 `JLinkExe` 约 0.5 s，**不适合高频遥测/连续调参**；流式数据请走 UART3。
- 硬件中断（1 ms TIMG0）仍运行，SWD 会短暂 halt，测速度时不要用它连续采样。

### 4.3 Python 调参脚本骨架

```python
import serial, time

s = serial.Serial('/dev/ttyUSB0', 115200, timeout=0.05)
time.sleep(0.1)

def send(cmd):
    s.write((cmd + '\n').encode())
    time.sleep(0.04)

def run_test(kp, ki, kd, target_left, target_right, dur=3.0):
    send('S 0'); send('E 0'); time.sleep(1.0)        # 等电机滑行停稳
    send(f'P {kp} {ki} {kd}')
    send('D 0')
    send('L 0.5 0.4')
    send(f'T {target_left} {target_right}')
    s.reset_input_buffer()
    send('S 20')                                    # 50 Hz 遥测
    send('E 1')
    t0 = time.time(); rows = []
    while time.time() - t0 < dur:
        line = s.readline()
        if line.startswith(b'D '):
            v = [int(x) / 1000.0 for x in line.decode().split()[1:5]]
            rows.append((time.time() - t0, *v))
    send('S 0'); send('E 0')                        # 停车并复位积分
    return rows
```

分析指标：

- 上升时间：到 `0.9 * target` 的时间
- 超调：峰值相对目标的比例
- 稳态误差：最后 0.5 s 均值相对目标误差
- 纹波：最后 0.5 s 峰峰值（至少 12.1 rad/s，属于量化）
- 反向/另一侧电机/不同目标速度都要重复验证

---

## 5. 标准调参步骤

1. **上电确认**：`Q` 返回 `D 0 0 0 0`；`E 0`，编码器 `now` 为 0。
2. **先确认硬件通路**（新板/新接线必做）：
   - 给一个小目标（如 `P 16.384 65.536 0; L 16384 6553.6; T 300 0; E 1`），确认 `now` 非 0、电机实际转动；
   - 若 `out` 升到限幅但 `now` 为 0：先查 12 V 电源、驱动板插件、线序；也可用 J-Link 读 TIMA1 `CC` 寄存器确认固件 PWM 确实在输出（TIMA1 基址 0x40862000，`LOAD` 偏移 0x1808，`CC0/CC1` 偏移 0x1810/0x1814；正常 300 rad/s 时 `CC0≈499`、`CC1=0`）。
3. **给初始参数**：建议从 `P 16.384 81.92 0`、`D 0`、`L 8192 6553.6` 开始（即旧量纲 `0.001/0.005`、`0.5/0.4`；由测试工程 0.03/0.15 按 1/30 再乘 16384 折算）。
4. **目标速度**：从 300 rad/s 左右开始（对应占空比约 0.29），分别测：
   - 左正/反、右正/反；
   - 低速 150、高速 450（接近 `out_max` 可达上限）；
   - 饱和目标 1000（验证限幅稳定、不积分爆炸）。
5. **按现象调参**：
   - **响应慢** → 适当增大 `k_p`；但过大出现振荡/噪声放大。
   - **稳态误差大 / 恢复慢** → 适当增大 `k_i`；但过大会在低速因量化产生大超调与缓慢极限环。
   - **微分**：本系统反馈有 12 rad/s 量化台阶，`k_d` 容易放大噪声，**保持 0**。
   - **死区 `dead_zone`**：可设为约 1 个量化步长（12~15 rad/s）以抑制量化引起的积分抖动，但会带来相应稳态误差；本工程最终未启用（`0`）。
   - 每次只改一个参数，并重复左右/正反转/多目标测试。
6. **收尾**：`E 0` 确认电机滑行停转；将最终参数写入 `Robot::Init()`，`kChassisMode` 改回 `kNormal`，重新编译烧录。

---

## 6. 实测结果与最终参数（2026-12-19）

环境：新板、12 V 电机供电、车轮架空、10 ms 控制周期、`counts_per_rev=52`。下表是在旧的占空比量纲下测得（`out_max=0.5`、`i_out_max=0.4`，等价新量纲 `8192/6553.6`）；换算到 ±16384 量纲只需把增益 ×16384。

最终参数（已写入 `Robot::Init()`）：

| 参数 | 值 |
|---|---|
| `k_p` | `16.384f`（旧量纲 `0.001f`） |
| `k_i` | `65.536f`（旧量纲 `0.004f`） |
| `k_d` | `0.0f` |
| `out_max` | `16384.0f`（当前满占空比；旧实测按 8192 / 0.5 占空比） |
| `i_out_max` | `6553.6f`（旧量纲 `0.4f`） |
| `dead_zone` | `0.0f`（默认） |
| `d_first` | `true` |

典型响应（4 s，50 Hz 遥测，最后 0.5 s 统计）：

| 工况 | 上升时间 | 稳态均值 / 误差 | 纹波（峰峰） |
|---|---|---|---|
| 左 +150 rad/s | ≈0.76 s | 152.9 (+1.9%) | 24.2 rad/s |
| 左 -150 rad/s | ≈0.78 s | -148.9 (+0.8%) | 12.2 rad/s |
| 左 +300 rad/s | ≈0.71 s | 301.1 (+0.4%) | 23.6 rad/s |
| 左 -300 rad/s | ≈0.65 s | -328.2 (-9.4%) | 59.9 rad/s |
| 左 +450 rad/s | ≈0.68 s | 436.5 (-3.0%) | 12.1 rad/s |
| 左 -450 rad/s | ≈0.66 s | -436.0 (+3.1%) | 12.3 rad/s |
| 右 +150 rad/s | ≈0.78 s | 148.9 (-0.8%) | 12.1 rad/s |
| 右 -150 rad/s | ≈0.68 s | -162.9 (-8.6%) | 12.1 rad/s |
| 右 +300 rad/s | ≈0.74 s | 320.2 (+6.7%) | 36.2 rad/s |
| 右 -300 rad/s | ≈0.74 s | -320.9 (-7.0%) | 36.4 rad/s |
| 右 +450 rad/s | ≈0.74 s | 421.1 (-6.4%) | 24.2 rad/s |
| 右 -450 rad/s | ≈0.72 s | -423.8 (+5.8%) | 23.7 rad/s |
| 左 +1000 rad/s（饱和） | — | 522.6（当时 `out_max=0.5` 限制下的饱和值） | 11.6 rad/s |

说明：

- 稳态误差有约 ±5% 的工况间波动，主要来自 12 rad/s 量化、积分在量化台阶间的缓慢摆动以及空载电机阻力的变化；
  这是当前 10 ms / 52 counts/rev 分辨率下的正常现象，不是失控。
- 上表饱和值来自当时 `out_max=0.5`（8192）；当前 `Robot::Init()` 使用满占空比 `out_max=16384`，可达转速更高，需按新 `out_max` 重新确认限流与安全。
- 测试工程参数 `Kp=0.03, Ki=0.15`（1560 counts/rev）与旧量纲的 `0.001/0.004~0.005` 物理上等价（相差约 30 倍速度单位换算；再乘 16384 即当前量纲）。

---

## 7. 调试技巧与常见问题

### 7.1 为什么低速时速度会“跳变/周期性冒尖”？

1 个编码器计数 / 10 ms = 12.1 rad/s。目标 150 rad/s 时，±1 个计数的误差是 8%。
积分会在一格误差上慢慢累积，直到推动电机跨过下一格，然后误差变负再退积分，表现为 1~2 s 周期的缓慢极限环/冒尖。
对策：降低 `k_i`、加 `dead_zone`（约 12~15 rad/s），或接受该量化误差。**不要**用“边沿软件时间去抖”解决编码器计数问题（测试工程已验证无效/变差）。

### 7.2 `out` 到限幅但 `now` 始终 0

按顺序排查：

1. 电机 12 V 电源是否上电、驱动板是否插好（最常见，本次调试第一次就是忘开 12 V）；
2. 车轮是否堵转；
3. 用 J-Link 读 TIMA1 的 `CC0/CC1` 是否随输出变化；
4. 编码器本身是否有计数（手动转轮子，读 `Q` 或 J-Link 看 `encoder_e1/e2`）；
5. `chassis_dbg_enable` 是否为 1、PID 参数是否全 0。

### 7.3 电机转了但一给目标就飞车/正反馈

- 确认调试模式回授使用**原始编码器符号**（当前 `UpdateDebug()` 已如此）；
- 正常模式要检查 `Mechanical::left_direction/right_direction` 与电机/编码器安装方向；
- 用 `E 0` 可立即停止并复位积分。

### 7.4 `T 0 0` 后电机还在转

PID 积分未释放；`E 0` 或 `Z` 会复位积分并置零输出（滑行）。
同理，J-Link 写 `target=0` 不等于停车，需写 `chassis_dbg_enable=0`。

### 7.5 串口命令没反应

- 确认打开的是 `/dev/ttyUSB0`、115200 8N1；
- 命令以 `\n` 结尾、一次一行、间隔 30~50 ms；
- 刚烧录后等 ≥1.2 s（`Robot::Init()` 有 1 s 延时 + IMU 初始化）；
- 调试串口偶发无响应时，可用 J-Link `r`/`g` 复位 MCU 恢复（本次调参中遇到过一次，复位后正常）。

### 7.6 SWD 与串口配合

- 烧录用 `jlink-flash`；
- 实时调参/采集用 UART3 文本命令，避免每一步都走 `JLinkExe` 导致的 ~0.5 s 阻塞；
- SWD 仅做参数读写兜底、寄存器/变量快照（如确认 PWM `CC` 寄存器）。

### 7.7 机械参数/单位

- 当前 `Chassis::Mechanical` 仍是占位值（轮半径 0.0325 m、轮距 0.15 m、减速比 30、编码器 13 线、右轮方向 -1）；
- 正常模式的目标/测量单位是电机轴 rad/s；换算到车体线速度前需实测机械参数；
- 调整机械参数不会改变速度环的 `Kp/Ki`（速度环工作在电机轴 rad/s 域），但会改变 CRSF 满杆对应的目标速度与是否饱和。

---

## 8. 验收标准

调参完成后应满足：

1. **基本功能**：左右电机按要求方向转动；`SetDuty > 0` 时编码器计数递增；`E 0` 后滑行停转。
2. **稳态精度**：典型目标速度（150~450 rad/s）下，稳态平均误差在量化允许范围内
   （参考实测：多数工况 ≤ ±5%，量化步长 12.1 rad/s 导致低速可能略大）。
3. **动态性能**：阶跃响应无明显持续振荡；上升时间约 0.6~0.8 s；超调按工况可接受。
4. **对称性**：正转/反转、左/右电机均可收敛；不得出现失控加速或飞车。
5. **饱和安全**：目标超过可实现转速时，输出稳定在 `out_max`（当前 16384=满占空比），积分限幅生效，不振荡、不发散。
6. **安全恢复**：`E 0`/`Z` 后 `out` 立即归 0，电机滑行；复位后默认 `chassis_dbg_enable=0`。
7. **回归**：最终参数写入 `Robot::Init()`、恢复 `kChassisMode=kNormal` 后编译通过；正常模式下上电/失联目标为 0。
8. **记录**：测试日期、板子/供电、参数、各工况结果与本文件保持一致（有变化时更新本文件）。
