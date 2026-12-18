# 任务：功能模块（Chassis / Bluetooth / MiniPC）

## 目标与完成判定

- `mod::Chassis`：差速正逆运动学、轮速换算、双电机速度环、归一化指令映射、Debug 模式与编码器速度滤波。
- `mod::Bluetooth` / `mod::Minipc`：串口字节流解析 `ControlCommand`、维护链路在线状态（两模块独立实现、允许代码重复）。
- 完成判定：编译通过；硬件上遥控/MiniPC 指令能正确驱动底盘。

## 文件所有权

- 可修改：`User/Module/Chassis/`、`User/Module/Bluetooth/`、`User/Module/MiniPC/`。
- 只读依赖：`../shared/Protocol/`、`User/Device/dev_motor.h`、`User/Driver/drv_uart.h`、`../shared/Algorithm/alg_*.h`。

## 当前进度

- Chassis：已完成归一化 `SetTarget`、`Limit`、`Mode::kNormal/kDebug`、调试变量 `chassis_dbg_*`、`SpeedFilter` 编码器速度滤波、README/pid-tuning 文档；**进行中**：PID 参数最终值、中值滤波抖动问题 [待确认]。
- Bluetooth：代码保留但 `Robot` 已不再实例化，改用 CRSF/MiniPC 策略 [待确认是否删除]。
- MiniPC：新增 `User/Module/MiniPC/mod_minipc.h/.cpp`（独立实现，接口同 Bluetooth，UART3 115200），已编译通过；**未硬件联调** [待确认]。

## 已修改文件清单

**已提交**
- `User/Module/Chassis/mod_chassis.h/.cpp`：差速运动学、`Init(pid, mode)`、`SetTarget*`、`TimerUpdateCallback`、`UpdateDebug`、`chassis_dbg_*`、原始符号反馈修复（`a9772be`）。
- `User/Module/Bluetooth/mod_bluetooth.h/.cpp`：保持原实现（未改动）。
- `User/Module/Chassis/README.md`、`pid-tuning.md`：模块说明与调参指南（`c2f1f8b`）。

**本批**
- `User/Module/Chassis/mod_chassis.h`：`Limit` 改为 `max_linear_velocity=0.6f`、`max_angular_velocity=3.0f`；新增 `GetLimit()`；成员改名 `motor_left_speed_`/`motor_right_speed_`/`encoder_left_`/`encoder_right_`、`encoder_*_filter_`。
- `User/Module/Chassis/mod_chassis.cpp`：`SetTarget*` 输入改归一化 -1~+1 并按 `Limit` 映射；正常模式反馈 `SetNowSpeed()` 用原始编码器符号；默认滤波改为 `SpeedFilter` 中值 3 点。
- `User/Module/Chassis/mod_speed_filter.h/.cpp`：新增滤波类（策略 `kNone/kEma/kMedian`，含 `EmaConfig`/`MedianConfig`/`Config`）。
- `User/Module/Chassis/README.md`、`pid-tuning.md`：同步滤波/量纲/归一化/16384 说明。
- `User/Module/MiniPC/mod_minipc.h/.cpp`：新增（未跟踪）。
- `CMakeLists.txt`：加入 `mod_speed_filter.cpp`、`mod_minipc.cpp` 及 include 路径。

## 关键决策

- **Chassis 输入归一化**：`SetTarget(linear, angular)` 接收 -1~+1，内部按 `Limit` 映射到最大速度（当前 0.6 m/s、3.0 rad/s）；协议物理量由上层除以 `GetLimit()` 归一化。
- **正常模式反馈符号**：`SetNowSpeed()` 直接用编码器原始符号；`SetTargetSpeed()` 乘 `gear_ratio * left/right_direction`。两者同时乘方向系数会在 `right_direction=-1` 时变成正反馈（右轮飞车），已修复。
- **Debug 模式**：`Mode::kDebug` 忽略 `SetTarget`，从 `chassis_dbg_*` 读取参数/目标并输出遥测；`chassis_dbg_enable=0` 时复位积分并滑行。
- **速度滤波**：独立类 `mod::SpeedFilter`，默认中值 3 点（`kEncoderSpeedFilterConfig`）；EMA 可配置为 `{kEma, EmaConfig{0.3f}, {}}`。此前 EMA(α=0.3) 实现已替换。
- **MiniPC 与 Bluetooth 分开写**：不抽公共基类/不共用代码，`mod::Minipc` 为独立副本；UART 由 `Robot` 注入（MiniPC 用 `uart3`）；500 ms 存活超时。
- `SetDuty` 与底盘目标都是异步写入，控制周期由上层决定（当前 10 ms）。

## 已否决方案

- 蓝牙/MiniPC 共用一个可配置类或公共基类：用户明确要求分开写，即使重复。
- 中值滤波直接用 `order=3` 替代 EMA 解决毛刺：毛刺消失但引入延迟，与当前偏大 PID 增益叠加导致剧烈抖动，待重新评估。
- 编码器边沿软件时间去抖：测试工程验证无效/变差，已退回。
- 不做里程计（当前需求）。

## 未解决问题

1. **PID 参数/滤波抖动 [待确认]**：`Robot::Init()` 当前 `k_p=20, k_i=400`（实验值）与实测稳定值 `16.384/65.536` 不一致；中值滤波下抖动明显，需要确认最终参数与滤波策略。
2. **`Limit` 0.6 m/s / 3.0 rad/s 为手动值 [待确认]**；`Mechanical` 仍为占位值（轮半径 0.0325 m、轮距 0.15 m、减速比 30、编码器 13 线、右轮方向 -1）。
3. **编码器偶发异常小值根因未修**（非法跳变/EXTI 双挂起/SysTick 竞态），滤波仅缓解。
4. **MiniPC 实际链路未验证** [待确认]；协议 `ControlCommand` 单位 mm/s、mrad/s。
5. `mod::Bluetooth` 未被使用，是否保留 [待确认]。

## 下一步

1. 按 `User/Module/Chassis/pid-tuning.md` 恢复/重调 PID，对比 EMA / 中值 / 级联滤波，确定最终配置。
2. 硬件联调 MiniPC：USB 串口 115200 发送协议帧，验证解析、500 ms 存活、失联清零。
3. 处理编码器毛刺根因（见 driver-device.md），确认 B 路外部上拉/共地。
4. 更新/确认与实际机械参数相关的 `Limit`、方向系数。

## 验证方法

```bash
./syscfg-gen.sh
cmake --preset tiarmclang
cmake --build build
jlink-flash -d MSPM0G3507 -f build/my_board.elf
```

硬件：CRSF 遥控或 MiniPC 帧控制；观察车轮方向、速度响应、`LED_BLE` 在线状态；调试模式用 UART3 命令行或 J-Link 读写 `chassis_dbg_*`。详见 `User/Module/Chassis/README.md`、`pid-tuning.md`。
