# mcu_msgs

下位机（MCU）状态消息定义包，供 `mcu_serial_bridge` 发布及上层节点订阅。

## 消息类型

| 文件 | 对应协议上行帧 | 说明 |
|---|---|---|
| `msg/MotionSensing.msg` | `MotionSensing` (0x02) | 运动传感数据 |
| `msg/OperatingStatus.msg` | `OperatingStatus` (0x03) | 运行状态数据 |
| `msg/McuState.msg` | — | 总状态，组合上面两者并带在线标志 |

数值字段统一为 `float64`，单位使用国际单位制（m/s、m/s²、rad/s）；
`mcu_serial_bridge` 直接读取协议中的 IEEE 754 `float` 字段并转换为 `float64`。

### MotionSensing.msg

| 字段 | 单位 |
|---|---|
| `encoder_left_velocity` / `encoder_right_velocity` | m/s |
| `imu_accel_x` / `imu_accel_y` / `imu_accel_z` | m/s² |
| `imu_gyro_x` / `imu_gyro_y` / `imu_gyro_z` | rad/s |

### OperatingStatus.msg

| 字段 | 说明 |
|---|---|
| `battery_level` | 电池电量，0~100，`float64` |
| `track_status` | 循迹状态，原样透传，`uint8` |
| `periph_status` | 外设状态位，与包内常量按位与判断，`uint8` |
| `running_status` | 运行状态，原样透传，`uint8` |
| `target_linear_velocity` | 目标线速度，m/s |
| `target_angular_velocity` | 目标角速度，rad/s |

`periph_status` 位常量（置 1 表示外设正常）：

| 常量 | 值 | 含义 |
|---|---|---|
| `PERIPH_IMU` | 1 | IMU |
| `PERIPH_COMM0` | 2 | 通信口 0 |
| `PERIPH_COMM1` | 4 | 通信口 1 |
| `PERIPH_COMM_SPP` | 8 | 蓝牙 SPP 通信 |
| `PERIPH_MOTOR_LEFT` | 16 | 左电机 |
| `PERIPH_MOTOR_RIGHT` | 32 | 右电机 |
| `PERIPH_EEPROM` | 64 | EEPROM（MAGIC 自检通过） |

### McuState.msg

| 字段 | 类型 | 说明 |
|---|---|---|
| `online` | `bool` | 下位机是否在线 |
| `motion` | `MotionSensing` | 运动传感数据 |
| `status` | `OperatingStatus` | 运行状态数据 |

`online` 为 `false` 时其余字段无效（发布方清零）。

## 依赖

`mcu_msgs` 为纯接口包，依赖 `rosidl_default_generators`，构建类型 `ament_cmake`。
