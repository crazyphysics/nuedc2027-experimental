# robot_bringup

整车总启动包：通过 `config/bringup.yaml` 选择运行模式，一条命令启动对应节点组，终端无需传参。

```bash
cd /home/lyh/nuedc/pc
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch robot_bringup bringup.launch.py
```

## 启动内容（由 `config/bringup.yaml` 的 `mode` 决定）

| 组件 | `mode: sim` | `mode: real` |
|---|---|---|
| Gazebo（world + 200Hz clock）+ spawn `diff_car` | ✅（`gazebo_gui` 控制 gzclient） | ❌ |
| `robot_state_publisher`（`mcu_visualization` 的 URDF） | ✅ `use_sim_time=true` | ✅ `use_sim_time=false` |
| `mcu_serial_bridge` | ❌ | ✅（自身 yaml，可被 `real.port` 覆盖） |
| `mcu_main_control` | ✅ `use_sim_time=true` + 模式覆盖 | ✅ `use_sim_time=false` + 模式覆盖 |
| `mcu_viz_node` | ✅ | ✅ |
| `rviz2` | `use_rviz` 控制 | `use_rviz` 控制 |
| `mcu_status_gui` | `use_status_gui` 控制 | `use_status_gui` 控制 |

## 配置与覆盖行为

`config/bringup.yaml`：

```yaml
bringup:
  mode: sim            # sim | real
  use_rviz: true
  use_status_gui: true
  gazebo_gui: true
  sim:
    publish_cmd_vel: true
  real:
    publish_cmd_vel: false
    # port: /dev/ttyUSB0
    # target_speed: 0.0
    # path_file: ""
```

**参数覆盖规则（ROS 2 parameters 列表从左到右，后者覆盖前者）**

- `mcu_main_control`：`[mcu_main_control.yaml, {use_sim_time, publish_cmd_vel, 以及 sim/real 段中出现的 target_speed/path_file}]`
  - `use_sim_time` 由模式决定（sim=true / real=false），总是覆盖；
  - `publish_cmd_vel`、`target_speed`、`path_file` 仅当 `sim`/`real` 段里写了该键时才覆盖；没写则用 `mcu_main_control.yaml` 的值；
  - 其余全部参数（`kf.*`、执行器限值、`lookahead_distance` 等）始终来自 `mcu_main_control.yaml`。
- `mcu_serial_bridge`（仅 real）：`[mcu_serial_bridge.yaml, {use_sim_time: false}]`，仅当 `real.port` 存在时再追加 `{port: ...}` 覆盖；其余参数（`baud_rate` 等）始终来自桥接自身 yaml。
- `robot_state_publisher` / `mcu_viz_node` / `rviz2` / `mcu_status_gui`：各自 yaml（如有）+ `{use_sim_time}`。
- `mcu_viz_node` 的 `wheel_radius`、`arrow_scale` 来自 `mcu_visualization.yaml`。

## 注意事项

1. **必须注意 `mode`**：`sim` 模式不会启动 `mcu_serial_bridge`（仿真插件直接发 `/mcu_state`）；`real` 模式不会启动 Gazebo，由 `mcu_serial_bridge` 从 `mcu_serial_bridge.yaml` 的 `port`（或 `bringup.yaml` 的 `real.port`）读真实串口。
2. **`publish_cmd_vel` 冲突**：主控与 `mcu_status_gui` 都会发 `/cmd_vel`。自动控制时主控 `publish_cmd_vel: true` 且 GUI 开关关闭；手动遥控时主控设 `false` 并在 GUI 打开「启用速度控制」。
3. **参数只在启动时读取**：改完 `bringup.yaml` 要重新 `ros2 launch`；运行中微调用 `rqt_reconfigure` / `ros2 param set`。
4. **默认值**：`real` 模式默认 `publish_cmd_vel: false`（手动 GUI 优先）；想真机自动控制改为 `true`。
5. **不要与子包的独立 launch 同时启动**：例如已运行 `ros2 launch mcu_main_control ...` 时再开 bringup 会起两个同名节点冲突；bringup 是总入口，单独启动仍可使用各包原有 launch。
6. 修改 `bringup.yaml` 中的 `mode` 后需重启；不支持运行中热切仿真/真机。
7. `sim` 模式的启动参数已从原 `diff_car_sim/config/sim_stack.yaml` 合并到本包统一维护；`diff_car_sim/launch/sim_stack.launch.py` 保留作为纯仿真联调入口。
