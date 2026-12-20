# Changelog

nuedc 上位机（`pc/`）ROS 2 工作空间变更日志，按功能包记录从初始搭建到当前的全部迭代。

日期格式：`YYYY-MM-DD`。包列表：`mcu_msgs`、`mcu_serial_bridge`、`mcu_status_gui`、
`mcu_visualization`、`mcu_main_control`、`diff_car_sim`、`robot_bringup`，
以及 `shared/` 侧的协议与控制模块更新。

---

## 2026-12-20

### mcu_main_control（新增）

下位机主控节点：把 `/mcu_state` 送入 `shared/Module` 控制链路，完成两状态 KF 定位、
可选纯追踪路径跟踪、执行器斜坡/限幅，输出 `/cmd_vel`、`/mcu/odom`、TF、`/mcu/path`。

- 订阅 `/mcu_state`（忽略 `online=false` 快照）；左右轮速换算为 BODY 系
  `v=(vl+vr)/2`、`ω=(vr-vl)/wheel_track`，陀螺 `imu_gyro_z` 原始读数进入 KF 估计零偏。
- 数据源超时（`stale_timeout`）或未收到首帧时冻结链路，按发布节拍发零 `/cmd_vel`。
- 支持 `.path` 路径文件（`path_file`），空则直行。
- 参数全部走 ROS 参数（yaml）并接入 `add_on_set_parameters_callback` 热更新，
  支持 `rqt_reconfigure` 在线调参，无需重编译：
  - `kf.*`：两状态 KF 全部可调参数（陀螺噪声上下限、零偏随机游走、噪声平滑、
    静止判定线性/角速度阈值、χ² 门限、零偏容许量、绝对上限、去抖/退出迟滞、
    进入静止航向修正开关及限幅、初始状态与方差）；
  - 执行器限值：`max_speed`、`max_acceleration`、`max_deceleration`、
    `max_omega`、`max_omega_acceleration`；
  - 节点级：`target_speed`、`path_file`、`lookahead_distance`、`stale_timeout`、
    `max_tick_dt`、`wheel_track`、`publish_tf`、`publish_cmd_vel`。
- 修改 KF/执行器/前视距离参数会重建 `interact`（位姿清零、跟踪重启）；
  修改 `target_speed`、`stale_timeout`、`max_tick_dt`、`wheel_track`、`publish_tf`、
  `publish_cmd_vel` 不重置位姿。
- **`publish_cmd_vel`**（默认 `true`，动态）：设为 `false` 时不发布任何 `/cmd_vel`
  （含超时零速），仅保留定位/融合与 odom/TF/path 输出，用于避免与 GUI 手动控制在
  `/cmd_vel` 上冲突。
- 发布 `/mcu/path` 历史轨迹（`path_publish_period`、`path_max_poses`）供 RViz 显示。
- 提供 `config/mcu_main_control.yaml`、`launch/mcu_main_control.launch.py`、README。

### diff_car_sim（新增）

Gazebo Classic 差速小车仿真包（从 `diff_car_control_ws/diff_car_sim` 移植，模型复用
`mcu_visualization/urdf`，插件输出改为现有上位机的 `/mcu_state`）。

- `cmd_vel_drive.cpp`（Gazebo 模型插件）：订阅 `/cmd_vel`（只用 `linear.x`、
  `angular.z`），`std::atomic` 跨线程传目标，物理线程 `ConnectWorldUpdateBegin`
  回调里按差速逆运动学 `Joint::SetVelocity` 驱动左右轮；`Reset()` 清零指令。
  轮距 `L = 0.15 m`（与 MCU `wheel_track`、`mcu_main_control` 一致），轮半径 0.03 m。
- `sensor_publisher.cpp`（Gazebo 模型插件）：模拟下位机遥测，直接发布 `/mcu_state`
  （`mcu_msgs/McuState`，默认 100 Hz）：`online=true`、左右轮线速度、六轴 IMU
  （开机按 `seed` 随机固定 bias + 高斯噪声，参数同原版：gyro/accel/wheel 的
  bias_max/sigma_max）、外设位 IMU/USB串口/左右电机正常、电量 100。
- 复用模型侧新增：`mcu_visualization/urdf/sim_drive_plugin.xacro`、
  `sim_sensor_plugin.xacro`，`mcu_robot.urdf.xacro` 加插件 include、轮子接触参数、
  万向球零摩擦与 `imu_joint` 的 `<preserveFixedJoint>true</preserveFixedJoint>`
  （RViz 忽略 `<gazebo>` 标签，模型仍为单一来源）。
- 世界与时钟：`world/diff_car_sim.world`（地面+阳光）、
  `config/gazebo_clock.yaml`（`/clock` 200 Hz）。
- `launch/diff_car_sim.launch.py`：Gazebo + `robot_state_publisher` + `spawn_entity.py`
  （实体名 `diff_car`，`gui:=true/false`）；`launch/sim_stack.launch.py` 为纯仿真
  联调入口（一键启 sim + 主控 + 可视化 + 状态 GUI，参数来自 `config/sim_stack.yaml`）。

### robot_bringup（新增）

整车总启动包：按 `config/bringup.yaml` 选择仿真或真机模式，一条命令启动全部节点，
终端无需传参。

- `mode: sim`：Gazebo（world + 200Hz clock + spawn）+ `robot_state_publisher` +
  `mcu_main_control` + `mcu_viz_node` + `rviz2` + `mcu_status_gui`，全部
  `use_sim_time=true`，不启动串口桥接。
- `mode: real`：`robot_state_publisher` + `mcu_serial_bridge` + `mcu_main_control`
  + `mcu_viz_node` + `rviz2` + `mcu_status_gui`，全部 `use_sim_time=false`，不启动 Gazebo。
- 界面开关：`use_rviz`、`use_status_gui`、`gazebo_gui` 均在 `bringup.yaml` 配置。
- 参数覆盖（ROS 参数从左到右后者覆盖前者，仅覆盖列出的键）：
  - `mcu_main_control`：`use_sim_time` 总按模式覆盖；`publish_cmd_vel`、
    `target_speed`、`path_file` 仅当 `sim`/`real` 段显式写出时覆盖；其余参数始终来自
    `mcu_main_control.yaml`；
  - `mcu_serial_bridge`（仅 real）：`use_sim_time` 总是覆盖，`port` 仅当 `real.port`
    写出时覆盖，其余来自 `mcu_serial_bridge.yaml`；
  - 其它节点仅覆盖 `use_sim_time`。
- 默认值：sim 模式 `publish_cmd_vel: true`（主控自动输出）；real 模式
  `publish_cmd_vel: false`（GUI 手动遥控优先）。
- 提供 README 说明覆盖行为与注意事项（模式切换需重启、勿与子包独立 launch 同启等）。

### mcu_visualization（新增 → 职责拆分）

下位机状态 RViz 可视化包。

- 提供等效整车 URDF（移植自 `diff_car_sim`，去掉 Gazebo 插件）：底盘 0.20×0.15×0.01 m、
  两轮半径 0.03 m、宽 0.02 m、前万向球、`imu_link` 位于两轮中点上方。
- 坐标系约定：`base_footprint` / `base_link` 原点位于**两轮轴线中点**（差速底盘原地
  旋转中心），底盘几何中心与万向球偏置在轮轴前方。
- `mcu_viz_node` 为纯显示辅助节点，订阅 `/mcu_state` 发布 `/joint_states`（轮子转角
  积分）、`/mcu/viz/markers`（实际/目标线速度箭头）、`/mcu/imu`。
- 提供 `rviz/mcu_visualization.rviz`（Fixed Frame `odom`，RobotModel/TF/Path/Markers，
  Odometry 大箭头默认关闭）与 launch（`robot_state_publisher` + `mcu_viz_node` + `rviz2`）。
- 修复：最初版本自带航位推算并发布 `/mcu/odom` + TF，与 `mcu_main_control` 冲突导致
  RViz 跳动；现已移除其定位/odom/TF/轨迹发布（`odom_estimator` 删除），
  `/mcu/odom`、TF、`/mcu/path` 由 `mcu_main_control` 唯一发布。
- 修复：模型旋转中心原本在底盘几何中心，已把 URDF 原点改到轮轴中点。
- 模型新增 Gazebo 仿真适配：`sim_drive_plugin.xacro` / `sim_sensor_plugin.xacro`、
  轮子接触参数、万向球零摩擦、`imu_joint` preserveFixedJoint，供 `diff_car_sim` 复用同一份模型。
- RViz 预设配置更新（用户实测调整后的显示布局/TF/Path/Markers 配置）。

### shared（更新）

- 用 `diff_car_control` 新版模块覆盖旧版：`shared/Algorithm/kalman/`（基于 Eigen 的
  KF/EKF 数学头文件）、`shared/Module/common`、`Module/locator`（两状态 KF）、
  `Module/path_tracker`（纯追踪）、`Module/path_loader`（`.path` v1/v2）、
  `Module/actuator`、`Module/interact`；删除旧 7 维定位 `Module/position` 与旧 `sensor`。
- `shared/CMakeLists.txt` 增加 `NUEDC_BUILD_CONTROL` 选项（默认 OFF，不影响 MCU 构建）
  与 `nuedc_control` 静态库（链接 Eigen3）。
- **两状态 KF 静止判定加固**（针对打滑时航向抖动）：
  - 新增打滑判据 `stationary_slip_tolerance`：`|(gz-b̂)-ω_wheel|` 超限拒绝判静止；
  - 收紧默认陀螺一致性：绝对上限 0.2→0.05 rad/s，容许量 0.02→0.01 rad/s；
  - 新增静止退出迟滞 `stationary_exit_debounce_time`（默认 0.1 s）；
  - 进入静止首拍航向修正改为可配开关 + 幅度限幅
    `stationary_theta_correction` / `stationary_max_theta_correction`（默认 0.02 rad）。

### mcu_status_gui（调整）

- 滑块保存值更新：`ANGULAR_SPEED` 3.0 → 1.3 rad/s。

### 文档

- 新增本变更日志 `pc/CHANGELOG.md`。

---

## 2026-12-19

### 工作空间初始化 + mcu_msgs（新增）

- 新建 ROS 2 工作空间 `pc/`，创建 `mcu_msgs` 消息包：
  - `MotionSensing.msg`（对应上行帧 0x02）、`OperatingStatus.msg`（0x03，含外设位常量）、
    `McuState.msg`（`bool online` + `motion` + `status`，话题 `/mcu_state`）。
- 数值字段统一 `float64` + 国际单位制（m/s、m/s²、rad/s）。
- 位常量 `PERIPH_*`：后续 `PERIPH_RESERVED` 改为 `PERIPH_EEPROM`（见协议变更）。

### mcu_serial_bridge（新增）

串口（`ttyUSB`）↔ ROS 话题桥接节点。

- 8N1 非阻塞 termios 读取；复用 `shared/Protocol` 的 `StreamParser` 解析上行帧；
  上行按 `timeout_ms`（100 ms）判在线 → 100 Hz 发布 `/mcu_state`，离线 → 1 Hz 发布
  `online=false` 全零消息。
- 订阅 `/cmd_vel`，换算为 `ControlCommand` 帧经串口下发；后改为**串口连接期间以
  100 Hz 持续下发**，超过 500 ms 无新 `/cmd_vel`（或从未收到）时下发 0 速度。
- `SerialPort`：`Write`（非阻塞写/短写处理/EAGAIN poll 等待）、`LastError`；
  用 `poll(POLLHUP/POLLERR/POLLNVAL)` 检测设备拔出（修复 `read()==0` 误判导致
  正常设备读不到、拔线检测失效的问题）。
- 设备打开失败不再回退 `/dev/ttyUSB0`，只重试配置设备；区分“找不到设备”（ENOENT）
  与其他错误日志。
- 日志：上线 INFO、离线 WARN（超过 X ms 未收到合法上行帧）、掉线原因带系统错误信息。
- 配置与启动：`config/mcu_serial_bridge.yaml`、`launch/mcu_serial_bridge.launch.py`、
  README、docs/protocol.md（共享协议文档副本）。
- 协议适配：随协议改为 SI 浮点后移除 ×1e-3 换算与 int16 限幅；同步 `PERIPH_EEPROM`。

### mcu_status_gui（新增）

下位机状态显示与键盘速度控制 GUI（PyQt5，参考 `keyboard_teleop` 的 two_wheel）。

- 上半部分展示 `/mcu_state` 全部字段：在线状态、左右轮速、IMU 加速度/角速度、电池、
  循迹/运行状态、目标速度、外设状态位（显示名：IMU、USB串口、右侧串口、左侧串口、
  左电机、右电机、EEPROM）。
- 底部复用 two_wheel 的运动参数滑块（前后/偏航 × 最大速度/加速度/减速度），
  修改实时下发并防抖写回 `common.py`。
- 二轮键位与斜坡规划与 two_wheel_teleop 一致（W/S、A/Q、D/E、空格、Shift 加速）。
- 「启用速度控制」自绘 `ToggleSwitch` 拨动开关（文字在左、开关在右，热键 `Tab`）：
  开启后 50 Hz 发布 `/cmd_vel`，关闭时立即补发一帧零速后不再发布。
- 修正关闭控制补发零速的时序；修正外设显示名。

### 协议 / 固件相关

- `shared/Protocol` 载荷物理量由 int16 定点（0.001）改为国际单位制 IEEE 754 `float`。
- `shared/Protocol` 外设位 bit6 由 `kPeriphReserved` 改为 `kPeriphEeprom`
  （EEPROM MAGIC 自检通过），PC 侧同步 `PERIPH_EEPROM`。
- 排查并归档下位机 MiniPC 模式遥测一次栈溢出问题（`mcu/BUG_REPORT.md`，栈 512 B 不足），
  由固件侧修复；上位机协议解析同时适配新协议。

### 基础设施

- 工作空间配置 `compile_commands.json`（由各包构建合并到根目录）+ `.vscode/settings.json`，
  解决 VS Code C/C++ 头文件路径报错；`.gitignore` 忽略 `build/`、`install/`、`log/`、
  `compile_commands.json`。
- 构建统一使用 `colcon build --symlink-install`。
