# diff_car_sim

Gazebo Classic 差速小车仿真包：用 `/cmd_vel` 驱动小车，并发布带 bias/噪声的
`/mcu_state`（模拟下位机 MCU 遥测），可直接接入 `mcu_main_control`、`mcu_status_gui`、
`mcu_visualization`，无需启动 `mcu_serial_bridge`。

模型复用 `mcu_visualization/urdf/mcu_robot.urdf.xacro`（含 Gazebo 插件标签），
几何与实车等效：底盘 0.20×0.15×0.01 m，轮半径 0.03 m，轮距（两轮中心距）0.15 m
与 MCU 固件一致。

## 目录结构

```
diff_car_sim/
├── src/
│   ├── cmd_vel_drive.cpp      # 插件 1: /cmd_vel -> 左右轮角速度 (Joint::SetVelocity)
│   └── sensor_publisher.cpp   # 插件 2: 发布带 bias/噪声的 /mcu_state
├── world/diff_car_sim.world   # 地面 + 阳光
├── config/gazebo_clock.yaml   # /clock 发布率 200 Hz (5 ms 粒度)
├── launch/diff_car_sim.launch.py
├── CMakeLists.txt
└── package.xml
```

## 构建与运行

```bash
cd /home/lyh/nuedc/pc
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select mcu_visualization diff_car_sim
source install/setup.bash
ros2 launch diff_car_sim diff_car_sim.launch.py           # 带 gzclient
ros2 launch diff_car_sim diff_car_sim.launch.py gui:=false # 无界面
```

launch 依次启动 gzserver/gzclient（本包 world + 200 Hz `/clock`）、
`robot_state_publisher`、`spawn_entity.py` 生成名为 `diff_car` 的模型，模型加载时
自动加载两个 Gazebo 插件。

### 一键联调（推荐）

```bash
ros2 launch diff_car_sim sim_stack.launch.py
```

一次性启动 Gazebo、`mcu_main_control`、可可视化（`mcu_viz_node` + `rviz2`）和
`mcu_status_gui`，所有需要仿真时间的节点通过 `config/sim_stack.yaml` 统一设置
`use_sim_time: true`，终端无需传参。仿真联调的启动参数（如 `publish_cmd_vel`）
改在 `config/sim_stack.yaml` 里即可。

可选的无界面/无显示调试开关：`gui:=false`（不启 gzclient）、`rviz:=false`（不启 rviz2）、
`status_gui:=false`（不启状态 GUI）。

手动遥控：把 `sim_stack.yaml` 里 `mcu_main_control.publish_cmd_vel` 设为 `false`
（或 `ros2 param set /mcu_main_control publish_cmd_vel false`），再在 GUI 里开启
「启用速度控制」。

单独启动控制节点时仍需在各自 yaml/命令行设置 `use_sim_time: true`。

## 话题接口

| 话题 | 类型 | 方向 | 说明 |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | 订阅 | 只用 `linear.x` (m/s) 和 `angular.z` (rad/s) |
| `/mcu_state` | `mcu_msgs/McuState` | 发布 100 Hz | `online=true`；左右轮线速度 m/s、六轴 IMU（带 bias+噪声）；外设位 IMU/USB串口/左右电机正常 |
| `/clock`、`/tf`、`/robot_description` | — | 发布 | Gazebo / robot_state_publisher 常规输出 |

## 控制原理

插件用 `Joint::SetVelocity` 直接设置关节角速度（Gazebo 关节速度马达闭环）：

```
v_l = v - ω·L/2   ->  左轮角速度 = v_l / r
v_r = v + ω·L/2   ->  右轮角速度 = v_r / r
v = linear.x, ω = angular.z, L = 0.15 m (与 MCU wheel_track 一致), r = 0.03 m
```

`linear.x`、`angular.z` 在 ROS 回调线程写入 `std::atomic`，物理线程的
`ConnectWorldUpdateBegin` 回调中统一写关节；仿真重置时清零目标。

## 传感器误差模型

`Load()`（开机标定）时用 `seed`（默认 42）初始化 `std::mt19937`，一次性生成：

- 陀螺：三轴固定 bias `U(-gyro_bias_max, +gyro_bias_max)`，`sigma ~ U(0, gyro_sigma_max)`
- 加速度计：三轴固定 bias `U(-accel_bias_max, +accel_bias_max)`，`sigma ~ U(0, accel_sigma_max)`
- 编码器：不加 bias，`sigma ~ U(0, wheel_sigma_max)`

每帧：`输出 = 真值 + bias + N(0, sigma)`；`status.target_*` 填当前实测运动学量。
参数在 `mcu_visualization/urdf/sim_sensor_plugin.xacro`：

| 参数 | 默认值 | 单位 |
|---|---|---|
| `wheel_separation` | 0.15 | m |
| `state_rate_hz` | 100.0 | Hz |
| `gyro_bias_max` | 0.01 | rad/s |
| `gyro_sigma_max` | 0.005 | rad/s |
| `accel_bias_max` | 0.05 | m/s² |
| `accel_sigma_max` | 0.05 | m/s² |
| `wheel_sigma_max` | 0.002 | m/s |
| `seed` | 42 | — |

启动日志会打印本次随机出的 bias/sigma，方便对照。

## 实现要点

1. **插件而非节点**：Gazebo Classic 没有独立控制器进程，改关节必须运行在 gzserver
   内；`gazebo_ros::Node::Get(sdf)` 在仿真进程内创建 ROS 2 节点。
2. **线程安全**：`/cmd_vel` 回调只写 `std::atomic`，关节更新在物理线程回调里完成。
3. **`imu_link` 保留**：URDF 中 `imu_joint` 加了 `<preserveFixedJoint>true</preserveFixedJoint>`，
   且 `imu_link` 带小惯性，传感器插件才能读到它的世界位姿/角速度。
4. **模型复用**：模型与 RViz 共用 `mcu_visualization/urdf`，Gazebo 插件标签与接触参数
   写在同一份 xacro 中（RViz/robot_state_publisher 会忽略 `<gazebo>` 标签）。
