# 任务：遥控来源（CRSF / MiniPC）

## 目标与完成判定

- 在 `Robot` 中通过策略选择遥控来源：CRSF 遥控器或 MiniPC（USB 串口协议）；当前选择见下。
- 完成判定：
  - `kRemoteSource = kMiniPc` 时能通过 UART3/USB 串口接收协议 `ControlCommand`，500 ms 无新命令判离线并清零底盘目标，`LED_BLE` 反映在线；
  - 切回 `kCrsf` 时 CRSF 遥控链路正常；`kDebug` 下调试命令行不被干扰。

## 文件所有权

- 可修改：`User/Device/dev_crsf.*`、`User/Module/MiniPC/`、`User/Interact/ita_robot.*`（与底盘调参共享）。
- 只读依赖：`../shared/Protocol/`、`User/Module/Chassis/mod_chassis.h`、`User/Bsp/bsp.h`、`User/Driver/drv_uart.h`。

## 当前进度

- 已完成：
  - 从旧板工程移植 `dev::Crsf`（UART_BLE 420000，单实例，`TimerAliveCallback` 存活），`Robot` 接入右摇杆 Y→线速度、X→角速度。
  - 新增独立 `mod::Minipc`（`User/Module/MiniPC/mod_minipc.h/.cpp`，与蓝牙模块代码重复但分开写），UART3（PB12/PB13，USB CH340，115200）中断接收，`StreamParser` 解析 `kControlCommand`，500 ms 存活超时。
  - `Robot` 增加 `RemoteSource` 策略：`kCrsf` / `kMiniPc`；当前 `kRemoteSource = Robot::RemoteSource::kMiniPc`。
  - `kDebug` 时 UART3 留给调试命令行，不初始化 MiniPC。
- 进行中/待验证：
  - **MiniPC 实际链路未硬件联调** [待确认]（协议帧发送、在线判定、速度换算、方向）。
  - CRSF 与 MiniPC 的切换后的手感/方向（`right_x` 符号、归一化 Limit）待确认。

## 已修改文件清单

**已提交**
- `User/Device/dev_crsf.h/.cpp`：新增（移植，`84aa2f2`）。
- `User/Interact/ita_robot.h/.cpp`：CRSF 接入、`TaskLoop`、调试命令行、`kChassisMode`（`84aa2f2`、`a9772be`）。
- `CMakeLists.txt`：加入 `dev_crsf.cpp` 等。

**本批**
- `User/Module/MiniPC/mod_minipc.h/.cpp`：新增（未跟踪）。
- `User/Interact/ita_robot.h`：新增 `RemoteSource`、`mod::Minipc minipc_`、`kMiniPc` 分支。
- `User/Interact/ita_robot.cpp`：`kRemoteSource = kMiniPc`、`Init()` 来源分支、10 ms 回调来源分支、MiniPC 协议换算。
- `CMakeLists.txt`：加入 `User/Module/MiniPC/mod_minipc.cpp` 与 include 路径。
- `my_board.syscfg`：`UART_BLE` 420000（已提交于 `bfca8b3`）；`UART3` 115200。

## 接口与行为

**来源选择**（`User/Interact/ita_robot.h` / `.cpp`）

```cpp
enum class RemoteSource : uint8_t
{
    kCrsf = 0,  // UART_BLE(420000) 上的 CRSF 接收机
    kMiniPc,    // UART3(USB 串口, 115200) 上的 MiniPC 协议控制
};
constexpr Robot::RemoteSource kRemoteSource = Robot::RemoteSource::kMiniPc; // 当前
```

**CRSF 路径**（`kCrsf`）
- `crsf_.Init()` 绑定 `uart_ble`；10 ms 回调每 20 次（200 ms）调用 `crsf_.TimerAliveCallback()`；
- `online = (GetStatus()==kEnabled) && !data.failsafe`；
- 目标：`linear_command = data.right_y`、`angular_command = data.right_x`（归一化 -1~+1，直接传 `Chassis::SetTarget`）；
- 200 ms 周期为手动修改值，`dev_crsf.cpp` 注释原为 50 ms [待确认]。

**MiniPC 路径**（`kMiniPc`）
- 串口：UART3（PB12/PB13，板载 CH340，115200 8N1），`Robot::Init()` 中 `minipc_.Init()`（仅 `kChassisMode != kDebug`）；
- 协议：`../shared/Protocol/protocol.h` 的帧格式，只处理 `FrameType::kControlCommand`（payload：`int16 linear_velocity` mm/s、`int16 angular_velocity` mrad/s）；
- 每 10 ms 调用 `minipc_.TimerAliveCallback(dt_s)`，500 ms 无新有效命令判离线；
- 归一化换算：

```cpp
const mod::Chassis::Limit &limit = chassis_.GetLimit();
linear_command  = (command.linear_velocity / 1000.0f)  / limit.max_linear_velocity;
angular_command = (command.angular_velocity / 1000.0f) / limit.max_angular_velocity;
```

- 失联/离线：`chassis_.SetTarget(0, 0)` 且 `status_led_.Off()`；在线：`status_led_.On()` 且下发目标；
- `mod::Minipc` 接口与 `mod_bluetooth` 相同：`Init()`、`GetControlCommand()`、`TimerAliveCallback(dt_s)`、`IsOnline()`、`SendOperatingStatus()`、`SendMotionSensing()`、`GetPacketLossRate()`。

**LED_BLE（PA4，低电平点亮）**：`Robot` 的 `status_led_` 传入 `led_ble`；当前无论 CRSF 还是 MiniPC 都表示所选遥控来源的在线指示（在线常亮、失联熄灭）。注意即使在 `kDebug` 模式下 `TimCalculatePeriodElapsedCallback` 仍会按来源更新 LED。

## 关键决策与理由

- **MiniPC 独立实现**：与 `mod_bluetooth` 复制实现（不抽基类、不共享），符合用户要求；路径放进已有 `User/Module/MiniPC/`。
- **UART 分配**：CRSF 用 `UART_BLE`（420000，SysConfig 已改）；MiniPC 用 USB 串口 `UART3`（115200，CH340 已实测回显）；`UART_COMM` 保留给 LedTest 协议解析。
- **调试模式冲突处理**：`kDebug` 时 UART3 归调试命令行（RX 回调单实例），跳过 `minipc_.Init()`；CRSF 与调试 CLI 可共存（不同 UART）。
- **协议单位换算**：MiniPC 下发物理量 mm/s、mrad/s，经 `Chassis::GetLimit()` 归一化后送入 `Chassis::SetTarget`（该接口为 -1~+1）。
- **存活检测**：MiniPC 完全仿照蓝牙模块（`command_count_` 计数喂狗，`alive_s_ > 0.5 s` 离线）；CRSF 使用其内部帧计数 + `TimerAliveCallback`。
- **已否决方案**：
  - 复用 `mod_bluetooth` 或抽公共串口控制基类（用户明确要求分开写）；
  - MiniPC 走 `UART_COMM`（用户指定 USB 串口 `UART3`）。

## 未解决问题

1. **MiniPC 未硬件联调** [待确认]：`mod_minipc` 仅编译通过，需用 USB 串口发送真实协议帧验证解析/在线/失联与底盘响应。
2. **CRSF 存活检查周期**：当前 200 ms（20×10 ms），与 `dev_crsf` 注释 50 ms 不一致 [待确认]。
3. **CRSF 方向符号**：`right_x` 直接作为角速度归一化指令（Chassis 定义逆时针为正），推右摇杆向右可能左转，待确认是否需要取反。
4. **`mod_bluetooth` 去留** [待确认]：仍参与 CMake 编译，但 `Robot` 已不再实例化。
5. **MiniPC 遥测上报**：`SendOperatingStatus/SendMotionSensing` 已实现但 `Robot` 当前不调用；是否需要上报待确认。
6. **调试 CLI 偶发无响应**：调参期间遇到一次，复位恢复，根因未定位 [待确认]。

## 下一步

1. 硬件联调 MiniPC：板载 USB 串口 `/dev/ttyUSB0` 115200，按协议发送 `ControlCommand` 帧；验证 500 ms 失联、`LED_BLE`、车轮响应与速度换算。
2. 确认 CRSF 方向与存活周期；若不再需要蓝牙模块，从 CMake/代码清理或明确保留。
3. 与底盘任务协调：确定最终 `Limit`、PID 参数后复测两路来源的控制效果。
4. MiniPC/策略改动已提交，后续更新测试工程文档（如需要）。

## 验证方法

```bash
./syscfg-gen.sh
cmake --preset tiarmclang
cmake --build build
jlink-flash -d MSPM0G3507 -f build/my_board.elf
```

- CRSF：`kRemoteSource = kCrsf`，接接收机（UART_BLE 420000），观察 `LED_BLE` 与底盘响应、失联停车。
- MiniPC：`kRemoteSource = kMiniPc`，PC `/dev/ttyUSB0` 115200 发送 `ControlCommand` 帧（可参考 `serial_tool/` 的帧构造/协议文档 `../shared/Protocol/protocol.md`），观察在线切换、`LED_BLE`、目标变化。
