# 任务：整车整合与任务层（Interact / Task）

## 目标与完成判定

- `Robot` 作为门面整合底盘、遥控来源（CRSF / MiniPC）、IMU、MIDI、LED 状态指示与 UART_COMM 点灯解析。
- Task 只负责板级初始化、1 ms 分频和回调注册。
- 完成判定：编译通过；新板上 CRSF 或 MiniPC 指令能正确驱动底盘，失联停车，调试命令行可用。

## 文件所有权

- 可修改：`User/Interact/`、`User/Task/`。
- 只读依赖：`User/Bsp/bsp.h`、`User/Module/*`、`User/Device/*`、`../shared/Protocol/`。
- 注意：`ita_robot.*` 同时承载底盘模式/调试 CLI 与遥控来源（与 [chassis-tuning.md](chassis-tuning.md)、[remote-control.md](remote-control.md) 共享，修改需同步）。

## 当前进度

- 已完成：
  - `Robot` 实现；Task 精简为 `BspInit()` + `Robot::Init()` + 1 ms→10 ms 分频；
  - 遥控来源策略 `RemoteSource { kCrsf, kMiniPc }`（当前 `kRemoteSource = kMiniPc`）；
  - 底盘 `kChassisMode = Mode::kNormal`（调参时可改 `kDebug`）；
  - 10 ms 控制回调：来源存活检测 → 目标归一化 → `Chassis::SetTarget` → `TimerUpdateCallback` → KEY1 覆盖；
  - `LED_BLE` 作为所选遥控来源在线指示；
  - `kDebug` 模式 UART3 调试命令行（`E/P/D/L/T/S/Q/Z`）与遥测；
  - `TaskLoop()` 每轮 `imu_.Read()`（IMU 阻塞读）；`dev::Midi` 播放开机音效。
- 进行中/待确认：
  - `Robot::Init()` 当前 PID 参数为 `k_p=20.0, k_i=400.0, k_d=0, out_max=16384, i_out_max=8192`（实验值）[待确认]；
  - MiniPC 链路未硬件联调 [待确认]。
- 未开始：100 ms / 1000 ms 回调实际逻辑。

## 已修改文件清单（当前相关）

- `User/Interact/ita_robot.h`：`Robot` 接口、`RemoteSource`、成员 `crsf_`/`minipc_`、调试 CLI 成员（部分已提交 `84aa2f2`/`a9772be`，MiniPC 相关已提交）。
- `User/Interact/ita_robot.cpp`：构造函数注入 `crsf_(uart_ble)`/`minipc_(uart3)`；`Init()` 按来源初始化、按 `kChassisMode` 初始化调试 CLI；`TimCalculatePeriodElapsedCallback()` 来源分支与归一化换算；`TaskLoop()` 读 IMU + 调试 CLI 轮询。
- `User/Task/tsk_config_and_callback.cpp`：`Robot robot(led_ble)`、1 ms 分频、UART_COMM 接收回调。
- `CMakeLists.txt`：加入 MiniPC/Chassis/CRSF 相关源文件与 include 路径。

## 关键决策与理由

- 全局 `class Robot`，不引入命名空间；`Init()` 无参数，模式/来源用编译期常量选择（`kChassisMode`、`kRemoteSource`）。
- `TimCalculatePeriodElapsedCallback(dt_s)` 为 10 ms 控制回调，`dt_s` 由 Task 用 SysTick 实测。
- 遥控来源通过 `RemoteSource` 分支实现，两套协议各自独立模块，不共享基类；`kDebug` 模式下 UART3 给调试命令行，不初始化 MiniPC。
- 控制指令统一为归一化 -1~+1：CRSF 直接给 `right_y/right_x`；MiniPC 将 `mm/s`、`mrad/s` 除以 `Chassis::GetLimit()`。
- KEY1 按下时覆盖速度环输出为电机 A/B 固定 50% 占空比（测试用）。
- `LED_BLE` 复用作当前遥控来源在线指示（原用于蓝牙链路）。
- UART_COMM 的 `LedTest` 解析保留在 `Robot::UartCommRxCallback()`。
- 100 ms/1000 ms 回调仅预留空函数。

## 已否决方案

- Task 内做业务逻辑：保持只做分频与回调注册。
- 引入 `Robot::Parameters` 聚合参数：目前用内部常量。
- 蓝牙/MiniPC 共用同一模块：按用户要求分开实现。

## 未解决问题

1. PID 参数当前实验值 [待确认]；中值滤波下抖动（详见 [chassis-tuning.md](chassis-tuning.md)）。
2. MiniPC 协议/存活未硬件验证 [待确认]（详见 [remote-control.md](remote-control.md)）。
3. 编码器偶发异常小值根因未修（详见 [driver-device.md](driver-device.md)）。
4. 100 ms/1000 ms 回调尚无逻辑；`SendOperatingStatus/SendMotionSensing` 目前未调用。
5. `kRemoteSource` 当前 `kMiniPc`，切回 CRSF 需重新编译烧录。

## 下一步

1. 确认最终 PID/滤波配置后更新 `Robot::Init()`。
2. 联调 MiniPC USB 串口链路并确认 `kRemoteSource` 默认值。
3. 视需求实现 100 ms/1000 ms 检测与 MiniPC 上行上报。
4. 清理/确认未使用的 `mod_bluetooth` 与旧文档。

## 验证方法

```bash
./syscfg-gen.sh
cmake --preset tiarmclang
cmake --build build
jlink-flash -d MSPM0G3507 -f build/my_board.elf
```

硬件：所选遥控来源在线时 `LED_BLE` 常亮、失联后熄灭且底盘目标清零；KEY1 按下电机 50% 占空比；UART_COMM `LedTest` 控制 `LED_PWR_1`；`kDebug` 下 UART3 115200 命令行可响应。
