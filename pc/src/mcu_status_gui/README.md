# mcu_status_gui

下位机状态显示与键盘速度控制 GUI 节点（参考 `keyboard_teleop` 的 two_wheel 设计）。

## 功能

- 订阅 `/mcu_state`（`mcu_msgs/McuState`），展示在线状态、运动状态（左右编码器速度、IMU 加速度/角速度）与运行状态（电量、循迹、运行状态、外设状态位、目标速度）。
- 底部提供与 `keyboard_teleop` 一致的运动参数滑块（前后/偏航 × 最大速度/加速度/减速度），修改实时生效并写回 `mcu_status_gui/common.py`。
- 键盘控制（二轮非全向底盘，键位与斜坡规划同 two_wheel_teleop）：
  - `W/S` 前后，`A/Q` 左转，`D/E` 右转，`空格` 停前后，`Shift` 加速（×2）。
- 「启用速度控制」拨动开关（快捷键 `Tab`）：开启后才运行按键定时器并发布 `/cmd_vel`（50 Hz）；关闭时立即补发一帧零速，之后不再发布任何消息。

## 依赖

- ROS 2 Humble（`rclpy`、`geometry_msgs`、`launch`、`launch_ros`）
- `mcu_msgs`、`python3-pyqt5`

## 构建与运行

```bash
cd /home/lyh/nuedc/pc
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch mcu_status_gui mcu_status_gui.launch.py
# 或
ros2 run mcu_status_gui mcu_status_gui
```

需配合 `mcu_serial_bridge` 一起运行：GUI 发布 `/cmd_vel`，桥接节点下发串口；桥接节点发布 `/mcu_state`，GUI 展示。
