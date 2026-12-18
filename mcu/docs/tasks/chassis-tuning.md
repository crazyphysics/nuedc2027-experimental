# 任务：底盘调参与编码器滤波

## 目标与完成判定

- 为 `mod::Chassis` 双电机速度环确定稳定、可用的 PID 参数与编码器速度滤波策略。
- 完成判定：
  - `Robot::Init()` 写入最终 PID 参数，左右电机在典型目标（150~450 rad/s 或对应车体速度）下收敛、无明显持续抖动；
  - 编码器偶发毛刺不影响速度环；
  - 调参过程、接口、验收标准有文档可复现。

## 文件所有权

- 可修改：`User/Module/Chassis/`、`User/Module/Chassis/pid-tuning.md`、`User/Module/Chassis/README.md`。
- `User/Interact/ita_robot.cpp` 的 PID 参数、`kChassisMode`、调试命令行与遥控来源共享，修改需协调 [remote-control.md](remote-control.md)。
- 只读依赖：`User/Device/dev_motor.h`、`User/Device/dev_qei.h`、`../shared/Algorithm/alg_pid.h`、`User/Device/dev_crsf.h`、`User/Module/MiniPC/`。

## 当前进度

- 已完成（2026-12-19）：
  - 给 `Chassis` 增加 `Mode::kDebug`（忽略 `SetTarget`，用 `chassis_dbg_*` 变量调 PID）；
  - 增加 UART3（115200）调试命令行与 J-Link 符号接口；
  - 实测调参（左/右、正反转、150/300/450/1000 rad/s）得到稳定参数与结果记录；
  - 增加独立滤波类 `mod::SpeedFilter`（`kNone/kEma/kMedian` + 配置结构体），默认 3 点中值；
  - 电机 PWM 改 20 kHz（见 [board-config.md](board-config.md)）。
- 进行中/未定：
  - 当前 `Robot::Init()` 中 PID 参数 `k_p=20.0, k_i=400.0, k_d=0, out_max=16384, i_out_max=8192` 为手动实验值，与实测稳定值不一致 [待确认]；
  - 中值 3 点滤波消除毛刺后闭环出现剧烈抖动（疑滤波延迟 + 增益过大）[待确认]。
- 未开始：
  - 编码器偶发异常小值的根因修复（属驱动/硬件任务，见 [driver-device.md](driver-device.md)）。

## 已修改文件清单

**已提交**
- `User/Module/Chassis/mod_chassis.h/.cpp`：`Mode`、调试变量、`SetTarget*` 调试守卫、`UpdateDebug`（`d494f03`、`a9772be`）；`SetTarget` 归一化、反馈符号修复等提交见 `git log`。
- `User/Interact/ita_robot.cpp`：`kChassisMode`、调试 CLI `E/P/D/L/T/S/Q/Z`、遥测 `D ...`（`a9772be`）。
- `User/Module/Chassis/README.md`、`pid-tuning.md`：模块说明、调参步骤、实测结果、验收标准（`c2f1f8b`，后续已同步归一化/量纲/滤波）。
- `User/Device/dev_motor.h/.cpp`、`../shared/Algorithm/alg_pid.h`：`SetPidParameters`、`SetParameters`、`out_max/i_out_max` 顺序修复（`d494f03`）；±16384 输出量纲（已提交 `dev_motor.*`）。

**本批**
- `User/Module/Chassis/mod_speed_filter.h/.cpp`：新增滤波类。
- `User/Module/Chassis/mod_chassis.cpp`：默认滤波配置改为中值 3 点、移除旧 EMA 变量、成员改名。
- `User/Module/Chassis/mod_chassis.h`：`Limit` 0.6/3.0、`GetLimit()`、滤波器成员。
- `User/Module/Chassis/README.md`、`pid-tuning.md`：同步 ±16384 量纲、归一化、滤波。
- `User/Interact/ita_robot.cpp`：当前 PID 参数为 `k_p=20.0, k_i=400.0, out_max=16384, i_out_max=8192`（本批）[待确认]。

## 关键决策与理由

- **PID 输出量纲 ±16384**（`MotorSpeedController::kPidOutputFullScale`）：±16384 ↔ 满占空比 ±1.0，解决参数量级过小不利于观察的问题；控制行为与旧量纲等价。
- **反馈符号修复**：`SetNowSpeed()` 用编码器原始符号，`SetTargetSpeed()` 乘 `direction * gear_ratio`；修复 `right_direction=-1` 时正反馈飞车（右轮停不下来）。
- **输入归一化**：`SetTarget(-1~1)` 按 `Limit`（当前 0.6 m/s、3.0 rad/s）映射，降低遥控灵敏度并统一“最大速度”定义。
- **独立滤波类**：`SpeedFilter` 策略枚举 + `EmaConfig{alpha}` / `MedianConfig{order}`，便于切换 EMA/中值/后续策略；默认中值 3 点（抑制孤立毛刺）。
- **调试接口**：UART3 CLI 用于高速遥测/在线调参，J-Link/SWD 用于烧录和符号兜底；`E 0/Z` 会复位积分并滑行（仅写目标 0 不能停车，积分会保持输出）。
- **已否决/回退方案**：
  - 只用 EMA(α=0.3)：毛刺仍可见，改为统一滤波类；
  - 编码器边沿软件时间去抖：测试工程验证无效/变差；
  - `SetDuty` 直接写硬件：保持异步。

## 未解决问题

1. **中值滤波下剧烈抖动**：`SpeedFilter` 中值 3 点会保持 1~2 个采样再跳变，引入 10~20 ms 延迟和非线性；当前 PID `k_p=20, k_i=400`（相比实测稳定值 `16.384/65.536` 约 1.22x/6.1x，且 `out_max` 为满占空比）叠加后振荡明显。需要先用实测稳定参数复测，再决定滤波策略（EMA / 中值+EMA / 仅对异常值限幅）。
2. **PID 最终参数 [待确认]**：实测稳定参数（旧量纲 `0.001/0.004/0.5/0.4`）换算新量纲为 `16.384/65.536/8192/6553.6`；当前代码是 `20.0/400.0/16384/8192`。
3. **`Limit` 最大值 0.6 m/s / 3.0 rad/s 为手动值 [待确认]**。
4. **编码器偶发异常小值**：中值滤波消除了显示毛刺但未解决根因；根因排查见 [driver-device.md](driver-device.md) 未解决问题 1。
5. **Debug CLI 偶发无响应**：调参中遇到一次，J-Link 复位恢复，未定位 [待确认]。

## 下一步

1. 将 `Robot::Init()` PID 恢复为 `k_p=16.384, k_i=65.536, out_max=8192, i_out_max=6553.6`，用当前中值 3 点复测；若仍抖动再对比 EMA(0.3) 与中值+EMA。
2. 确定最终参数/滤波配置后同步更新 `pid-tuning.md` 的实测表与 `README.md`。
3. 修复编码器毛刺根因后，复测反转工况的 `now_speed` 与 `error_count`。
4. 实测机械参数并更新 `Chassis::Mechanical`、`Limit`。
5. 更新 `README.md`/`pid-tuning.md` 中当前 PID 示例与验收记录。

## 验证方法

完整调试命令行、脚本骨架、实测表与验收标准见 `User/Module/Chassis/pid-tuning.md`；模块接口见 `User/Module/Chassis/README.md`。

```bash
cmake --preset tiarmclang
cmake --build build
jlink-flash -d MSPM0G3507 -f build/my_board.elf
```

- 调参：`kChassisMode = kDebug`，UART3 115200 发送 `P/D/L/T/S/E`，或 J-Link 读写 `chassis_dbg_*`。
- 验收：左右电机正反转/多目标稳态误差在量化允许范围、无持续振荡、`E 0` 立即滑行、饱和时稳定在限幅。
