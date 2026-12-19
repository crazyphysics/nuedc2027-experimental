# mcu_serial_bridge

下位机串口（`/dev/ttyUSB*`）通信桥接节点：读取串口字节流，用共享协议库
`../shared/Protocol` 解析上行帧，转换为 `mcu_msgs/McuState` 发布到 `/mcu_state`。

## 功能

- 8N1、无流控、非阻塞 termios 读取串口。
- 解析协议上行帧 `MotionSensing` (0x02) 与 `OperatingStatus` (0x03)，载荷物理量直接为国际单位制 `float`（m/s、m/s²、rad/s）。
- `OperatingStatus.periph_status` bit6 表示 EEPROM MAGIC 自检是否通过，详见 `docs/protocol.md`。
- 在线（`timeout_ms` 内收到有效上行帧）时以 `publish_rate_hz`（默认 100 Hz）发布 `/mcu_state`。
- 离线时以 `offline_publish_rate_hz`（默认 1 Hz）发布 `online=false`、其余字段清零的消息。
- 串口打开失败或读取报错后每 1 秒重试同一配置设备，不回退到其他串口。
- 订阅 `/cmd_vel`（`geometry_msgs/Twist`），取 `linear.x`（vx）与 `angular.z`（偏航角速度）；串口连接期间按 `publish_rate_hz`（默认 100 Hz）持续下发 `ControlCommand`，超过 500 ms 未收到新 `/cmd_vel` 或从未收到时下发 0 速度。

## 依赖

- ROS 2 Humble（`rclcpp`、`launch`、`launch_ros`、`geometry_msgs`）
- `mcu_msgs`
- `/home/lyh/nuedc/shared/Protocol` 头文件（header-only，CMake 按相对路径 `../../../shared/Protocol` 引用）

## 构建

```bash
cd /home/lyh/nuedc/pc
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

## 运行

```bash
source install/setup.bash
ros2 launch mcu_serial_bridge mcu_serial_bridge.launch.py
```

launch 会自动加载 `config/mcu_serial_bridge.yaml`。需要改配置时直接编辑该 yaml（`--symlink-install` 下无需重新构建）。

单独运行节点（手动指定参数文件）：

```bash
ros2 run mcu_serial_bridge mcu_serial_bridge_node --ros-args \
  --params-file $(ros2 pkg prefix mcu_serial_bridge)/share/mcu_serial_bridge/config/mcu_serial_bridge.yaml
```

## 参数（`config/mcu_serial_bridge.yaml`）

| 参数 | 默认值 | 说明 |
|---|---|---|
| `port` | `/dev/ttyUSB0` | 串口设备路径；找不到设备时持续重试该设备，不回退其他串口 |
| `baud_rate` | `115200` | 波特率 |
| `timeout_ms` | `100` | 在线超时时间（ms），超时无有效上行帧判定离线 |
| `publish_rate_hz` | `100.0` | 在线时 `/mcu_state` 发布频率（Hz） |
| `offline_publish_rate_hz` | `1.0` | 离线时发布频率（Hz） |

## 话题

| 话题 | 类型 | 方向 | 说明 |
|---|---|---|---|
| `/mcu_state` | `mcu_msgs/msg/McuState` | 发布 | 下位机总状态，见 `mcu_msgs/README.md` |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 订阅 | `linear.x` (m/s) → 线速度，`angular.z` (rad/s) → 偏航角速度，组 `ControlCommand` 帧下发 |

## 目录结构

```
mcu_serial_bridge/
├── CMakeLists.txt
├── docs/
│   └── protocol.md              # 上位机协议说明（共享协议文档副本）
├── package.xml
├── config/
│   └── mcu_serial_bridge.yaml   # 节点参数
├── launch/
│   └── mcu_serial_bridge.launch.py
├── include/mcu_serial_bridge/
│   ├── bridge_node.hpp          # 桥接节点: 定时读串口、解析、定时发布
│   └── serial_port.hpp          # termios 非阻塞串口封装
└── src/
    ├── bridge_node.cpp
    ├── serial_port.cpp
    └── main.cpp
```

## 故障行为

- **找不到设备**：每 1 秒重试打开并打节流 WARN，话题 1 Hz 发布 `online=false` 全零消息。
- **中途拔出**：读错误时关闭串口并进入重连；最迟 `timeout_ms` 后判离线并打 WARN，1 Hz 发布离线消息。
- **协议不匹配 / 波特率错误**：坏帧被 `StreamParser` 丢弃并重同步，非 0x02/0x03 帧直接忽略；表现为一直或超时后离线。
- **未实现下行帧**：除 `/cmd_vel` → `ControlCommand` (0x01) 外，`LedTest`、`QueryRequest`、`ParamSetter` 等下行帧当前未处理。
