# nuedc

2027 NUEDC 差速小车工程仓库，当前为**试验版本**。

仓库由三部分组成：

- **`mcu/`**：MSPM0G3507 下位机固件（C/C++，CMake + Ninja + tiarmclang）。
- **`pc/`**：ROS 2 Humble 上位机工作空间（串口桥接、主控、可视化、GUI、Gazebo 仿真、总启动包）。
- **`shared/`**：上下位机共用的平台无关代码（通信协议、算法、定位/跟踪/执行器控制模块）。

## 系统概览

```mermaid
flowchart LR
    MCU["mcu/ (MSPM0G3507)"]
    BRIDGE["mcu_serial_bridge"]
    MAIN["mcu_main_control"]
    VIZ["mcu_visualization (RViz)"]
    GUI["mcu_status_gui (键盘遥控)"]
    SIM["diff_car_sim (Gazebo)"]
    BRINGUP["robot_bringup (总启动包)"]

    BRIDGE <-- 串口 / 协议帧 --> MCU
    BRIDGE -- "/mcu_state" --> MAIN
    MAIN -- "/cmd_vel" --> BRIDGE
    MAIN -- "/mcu/odom /mcu/path TF" --> VIZ
    SIM -- "/mcu_state" --> MAIN
    GUI -- "/cmd_vel" --> BRIDGE
    BRIDGE -- "/mcu_state" --> GUI
    BRINGUP -. 按 sim/real 模式启动 .-> BRIDGE
    BRINGUP -.-> MAIN
    BRINGUP -.-> VIZ
    BRINGUP -.-> GUI
    BRINGUP -.-> SIM
```

## 目录说明

### `mcu/` —— 下位机固件

MSPM0G3507 整车业务固件：差速底盘速度环、CRSF 遥控、MiniPC 100 Hz 遥测、IMU、
电池采样、指示灯与提示音等。包含 `Driver/`（外设驱动适配）、`Device/`（电机、编码器、
IMU、蜂鸣器等设备）与 `Module/`（底盘、指示灯等业务模块）。

- [mcu/README.md](mcu/README.md) · [mcu/pinout.md](mcu/pinout.md) · [mcu/CHANGELOG.md](mcu/CHANGELOG.md)

### `pc/` —— ROS 2 上位机

| 功能包 | 作用 |
|---|---|
| `mcu_msgs` | 下位机状态消息定义 |
| `mcu_serial_bridge` | 串口 ↔ ROS 话题桥接，提供 `/mcu_state`、下发 `/cmd_vel` |
| `mcu_main_control` | 主控节点：KF 定位 → 纯追踪路径跟踪 → 执行器限幅，输出 `/cmd_vel`、`/mcu/odom`、TF、`/mcu/path` |
| `mcu_visualization` | 整车 URDF、RViz 预设与可视化辅助节点 |
| `mcu_status_gui` | 下位机状态显示 + 键盘速度控制 GUI |
| `diff_car_sim` | Gazebo Classic 差速小车仿真，可直接发布 `/mcu_state` |
| `robot_bringup` | 总启动包，按 `sim`/`real` 模式一键启动全部节点 |

各包详细说明见对应 `pc/src/<包名>/README.md`，迭代记录见 [pc/CHANGELOG.md](pc/CHANGELOG.md)。

```bash
cd pc
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch robot_bringup bringup.launch.py
```

### `shared/` —— 共享协议与控制模块

- **`Protocol/`**：上下位机通信协议库（定长帧、CRC-16/MODBUS、SI 单位浮点载荷），
  详见 [shared/Protocol/README.md](shared/Protocol/README.md)。
- **`Module/`**：平台无关控制模块，依次为 `locator`（两状态 KF 定位）、`path_tracker`
  （纯追踪）、`actuator`（斜坡/限幅），由 `interact` 串联；另有 `path_loader` 读取 `.path` 路径文件。
  各模块说明见对应目录 README。

## 许可证

本项目使用 [Apache License 2.0](LICENSE)。
