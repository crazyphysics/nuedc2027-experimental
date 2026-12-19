# mcu_main_control

下位机主控节点：把 `/mcu_state` 中的轮速与陀螺送入 `shared/Module` 的控制链路，完成
**两状态 KF 定位 → 纯追踪路径跟踪（可选）→ 执行器斜坡/限幅**，输出 `/cmd_vel` 与
`/mcu/odom` + TF。

## 控制链路

```
/mcu_state (mcu_msgs/McuState)
   │  encoder_left/right_velocity (m/s) -> v=(vl+vr)/2, ω=(vr-vl)/wheel_track
   │  imu_gyro_z (rad/s, 含零偏)
   v
interact::Tick(dt)                         (shared/Module/interact)
   ├─ locator 两状态 KF  x=[θ, gyro_bias]   (shared/Module/locator, kalman 头文件在 shared/Algorithm/kalman)
   │    运动: θ += (gz-b)·dt; 静止: 冻结 θ, 观测 b ; 位置由编码器 v 积分
   ├─ path_tracker 纯追踪: 弧长前视点 -> κ = 2y/(x²+y²)    (配置 path_file 时启用)
   └─ actuator: ω=v·κ 限幅/角加速度斜坡, 线速度加减速斜坡
   v
/cmd_vel (Twist) + /mcu/odom (Odometry) + TF odom->base_footprint
```

本节点是 `/mcu/odom`、`odom -> base_footprint` TF 和 `/mcu/path` 的**唯一发布者**；
`mcu_visualization` 包只提供 URDF/RViz/轮子关节/速度箭头，不再发布位姿。

## 接口

| 方向 | 话题 | 类型 | 说明 |
|---|---|---|---|
| 订阅 | `/mcu_state` | `mcu_msgs/McuState` | `online=false` 快照被忽略（按超时处理） |
| 发布 | `/cmd_vel` | `geometry_msgs/Twist` | `linear.x` (m/s)、`angular.z` (rad/s) |
| 发布 | `/mcu/odom` | `nav_msgs/Odometry` | `header.frame_id=odom`，`child_frame_id=base_footprint` |
| 发布 | `/mcu/path` | `nav_msgs/Path` | 历史轨迹（每 `path_publish_period` 采样，最多 `path_max_poses` 点） |
| TF | `odom -> base_footprint` | `tf2` | 可通过 `publish_tf` 关闭 |

无有效样本（未收到首帧、超过 `stale_timeout`、下位机离线）时冻结控制链路并按发布节拍
持续发布零 `/cmd_vel`。

## 参数（`config/mcu_main_control.yaml`）

所有 KF / 执行器 / 跟踪参数都通过 ROS 参数暴露并注册了参数回调，**运行期可用
`rqt_reconfigure` 或 `ros2 param set` 在线修改，无需重新编译**。

### 节点级

| 参数 | 默认 | 热更新 | 说明 |
|---|---|---|---|
| `mcu_state_topic` | `/mcu_state` | 否（只读） | 状态话题 |
| `cmd_vel_topic` | `/cmd_vel` | 否（只读） | 速度指令话题 |
| `odom_topic` | `/mcu/odom` | 否（只读） | 里程计话题 |
| `odom_frame` / `base_frame` | `odom` / `base_footprint` | 否（只读） | 坐标系名 |
| `publish_tf` | `true` | 是 | 是否发 TF |
| `publish_cmd_vel` | `true` | 是 | 是否发布 `/cmd_vel`；设为 `false` 时不发任何速度指令（含超时零速），仅做定位/融合与 odom/TF/path 输出，可避免与 GUI 手动控制同时发布 `/cmd_vel` 冲突 |
| `tick_rate_hz` / `publish_rate_hz` | `100.0` / `100.0` | 否（只读） | Tick / 发布频率 Hz |
| `stale_timeout` | `0.5` s | 是 | 无有效样本超时，0 关闭 |
| `max_tick_dt` | `1.0` s | 是 | 单拍 dt 上限 |
| `wheel_track` | `0.15` m | 是 | 两轮中心距（与 MCU 一致） |
| `target_speed` | `0.0` m/s | 是（不重置位姿） | 目标线速度，钳到 `[0, max_speed]` |
| `path_file` | `""` | 是（重新加载） | 可选 `.path` 路径文件，空表示直行 |
| `lookahead_distance` | `0.5` m | 是（重置位姿） | 纯追踪前视距离 |
| `path_publish_period` | `0.1` s | 否（只读） | `/mcu/path` 轨迹采样周期 |
| `path_max_poses` | `500` | 否（只读） | 轨迹最大保留点数 |

### 执行器限值（热更新，修改会重置位姿与跟踪）

| 参数 | 默认 | 说明 |
|---|---|---|
| `max_speed` | `0.5` m/s | 最大线速度 |
| `max_acceleration` | `0.5` m/s² | 最大线加速度 |
| `max_deceleration` | `1.0` m/s² | 最大线减速度 |
| `max_omega` | `1.0` rad/s | 最大角速度 |
| `max_omega_acceleration` | `2.0` rad/s² | 最大角加速度 |

### 两状态 KF 参数（`kf.*`，热更新，修改会重置位姿与跟踪）

| 参数 | 默认 | 说明 |
|---|---|---|
| `kf.gyro_sigma` | `0.01` rad/s | 陀螺噪声初值/回退 |
| `kf.gyro_sigma_min` / `max` | `1e-4` / `0.1` rad/s | 静止窗口动态估计的夹紧范围 |
| `kf.bias_walk_sigma` | `0.001` rad/s | 零偏随机游走（固定，不自适应） |
| `kf.noise_alpha` | `0.05` | 陀螺噪声估计指数平滑系数 (0,1] |
| `kf.stationary_linear_threshold` | `0.02` m/s | 静止判定线速度阈值 |
| `kf.stationary_angular_threshold` | `0.05` rad/s | 静止判定轮速角速度阈值 |
| `kf.stationary_chi2_gate` | `6.63` | 陀螺一致性 χ² 门限 |
| `kf.stationary_gyro_allowance` | `0.01` rad/s | 零偏漂移容许量 |
| `kf.stationary_abs_gyro_bound` | `0.05` rad/s | 一致性绝对上限 |
| `kf.stationary_slip_tolerance` | `0.05` rad/s | 打滑判据: 轮速与陀螺(减零偏)角速度之差上限 |
| `kf.stationary_debounce_time` | `0.5` s | 进入静止的去抖时间 |
| `kf.stationary_exit_debounce_time` | `0.1` s | 退出静止的迟滞时间（防临界抖动） |
| `kf.stationary_theta_correction` | `true` | 进入静止首拍是否允许顺带修正航向 |
| `kf.stationary_max_theta_correction` | `0.02` rad | 上述航向修正的最大幅度 |
| `kf.initial_theta` / `kf.initial_bias` | `0.0` / `0.0` | 初始状态 |
| `kf.initial_variance_theta` / `bias` | `1e-4` / `1e-2` | 初始方差 |

> 注意：除 `target_speed`、`stale_timeout`、`max_tick_dt`、`wheel_track`、`publish_tf`
> 外，修改 KF/执行器/前视距离/路径参数会调用 `interact::SetConfig` 重新初始化滤波器，
> **位姿会清零、路径跟踪重新开始**（这是为了支持热调参的简化代价）。

## 运行

```bash
cd /home/lyh/nuedc/pc
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

# 需要 mcu_serial_bridge 提供 /mcu_state
ros2 launch mcu_main_control mcu_main_control.launch.py

# 在线调参
rqt_reconfigure            # 选择 /mcu_main_control 节点
ros2 param set /mcu_main_control target_speed 0.3
ros2 param set /mcu_main_control kf.gyro_sigma 0.02
```

## 依赖

- `shared/Module/{common,locator,path_tracker,path_loader,actuator,interact}` 与
  `shared/Algorithm/kalman`（Eigen3）；通过 `shared/CMakeLists.txt` 的
  `NUEDC_BUILD_CONTROL` 选项构建 `nuedc_control` 静态库。
- ROS 2 Humble：`rclcpp`、`mcu_msgs`、`geometry_msgs`、`nav_msgs`、`tf2_ros`。

## 已知限制

- 无绝对航向参考，长时间定位会缓慢漂移；位置依赖编码器纵向速度（打滑会污染 x/y）。
- 修改 `tick_rate_hz` / `publish_rate_hz` 需要重启节点。
- 纯追踪安全条件：`max_omega > 2·v/lookahead_distance`，否则到不了路径起点会绕圈。
