# mcu_visualization

下位机状态的 RViz 可视化包：提供等效整车 URDF 模型、RViz 预设配置，以及一个只做
显示辅助的 `mcu_viz_node`。

**定位/odom/TF 由 `mcu_main_control` 统一发布**（避免重复发布导致 RViz 跳动），本包
只负责:

- 订阅 `/mcu_state`，发布：
  - `/joint_states`：左右轮转角（由轮速积分），驱动 URDF 轮子转动；
  - `/mcu/viz/markers`：实际线速度箭头（绿）与目标线速度箭头（橙）；
  - `/mcu/imu`：IMU 角速度/加速度（orientation 标为不可用）；
- 启动 `robot_state_publisher`（加载 `urdf/mcu_robot.urdf.xacro`）与 `rviz2`。

## 模型

`urdf/mcu_robot.urdf.xacro` 移植自 `diff_car_sim`，几何与实车等效：
底盘 0.20 × 0.15 × 0.01 m，两轮半径 0.03 m、宽 0.02 m，前万向球，`imu_link` 位于两轮中点上方。
参数集中在 `urdf/common_properties.xacro`。

**坐标系原点**：`base_footprint` / `base_link` 位于两轮轴线中点在地面的投影，即差速底盘
原地旋转中心；底盘几何中心、万向球位于轮轴前方。

## 参数（`config/mcu_visualization.yaml`）

| 参数 | 默认值 | 说明 |
|---|---|---|
| `wheel_radius` | `0.03` | 轮半径 m，与 URDF 一致 |
| `arrow_scale` | `0.5` | 箭头长度 = 速度 × arrow_scale (s) |

## 话题

| 话题 | 类型 | 方向 | 说明 |
|---|---|---|---|
| `/mcu_state` | `mcu_msgs/McuState` | 订阅 | 下位机状态 |
| `/mcu/odom` | `nav_msgs/Odometry` | （由主控发布） | 显示轨迹/位姿 |
| `/mcu/path` | `nav_msgs/Path` | （由主控发布） | RViz Path 显示 |
| `/joint_states` | `sensor_msgs/JointState` | 发布 | 轮子转动 |
| `/mcu/viz/markers` | `visualization_msgs/MarkerArray` | 发布 | 实际/目标速度箭头 |
| `/mcu/imu` | `sensor_msgs/Imu` | 发布 | IMU 数据 |
| TF `odom -> base_footprint` | tf2 | （由主控发布） | 车体位姿 |

## 构建与运行

```bash
cd /home/lyh/nuedc/pc
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch mcu_visualization mcu_visualization.launch.py
```

需要同时运行 `mcu_serial_bridge`（提供 `/mcu_state`）和 `mcu_main_control`（提供
`/mcu/odom`、TF、`/mcu/path`）。RViz 预设 Fixed Frame 为 `odom`，显示 RobotModel、TF、
Path、Markers，Odometry 大箭头默认关闭。
