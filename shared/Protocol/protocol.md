# 车上下位机通信协议

> **版本说明**：自 2026-12-19 起，业务载荷中的物理量由 16 位定点整数改为
> IEEE 754 单精度浮点（binary32），单位统一为国际单位制。新旧载荷字节格式不兼容，
> 上下位机必须同时升级。完整 API、分帧与恢复规则见 [README.md](README.md)。

## 1. 帧格式

```
| 0xA5 | type(1B) | length(1B) | payload(length B) | crc16 LE(2B) | 0x5A |
```

- 帧头 `0xA5`，帧尾 `0x5A`，`type` / `length` 各 1 字节，`crc16` 为
  CRC-16/MODBUS 小端 2 字节。
- CRC 覆盖 `type + length + payload`，不包含帧头、帧尾和 CRC 本身。
- `payload` 按结构体字段顺序直接 `memcpy` 到线上，1 字节对齐，小端字节序。
- 所有浮点字段为 IEEE 754 binary32（`sizeof(float) == 4`），不做定点缩放、舍入或限幅。
- 线上帧长度 = `payload 长度 + 6`。

## 2. 上行载荷

### MotionSensing — 运动传感，32 B

| 偏移 | 字段 | 类型 | 单位 | 说明 |
|---:|---|---|---|---|
| 0 | `encoder_left_velocity` | `float` | m/s | 左轮编码器线速度，前进为正 |
| 4 | `encoder_right_velocity` | `float` | m/s | 右轮编码器线速度，前进为正 |
| 8 | `imu_accel_x` | `float` | m/s² | IMU 加速度 X |
| 12 | `imu_accel_y` | `float` | m/s² | IMU 加速度 Y |
| 16 | `imu_accel_z` | `float` | m/s² | IMU 加速度 Z |
| 20 | `imu_gyro_x` | `float` | rad/s | IMU 角速度 X |
| 24 | `imu_gyro_y` | `float` | rad/s | IMU 角速度 Y |
| 28 | `imu_gyro_z` | `float` | rad/s | IMU 角速度 Z |

### OperatingStatus — 运行状态，12 B

| 偏移 | 字段 | 类型 | 单位/取值 | 说明 |
|---:|---|---|---|---|
| 0 | `battery_level` | `uint8_t` | 0~100 | 电池电量百分比 |
| 1 | `track_status` | `uint8_t` | 上层定义 | 循迹状态 |
| 2 | `periph_status` | `uint8_t` | 位掩码 | 外设状态，见下表 |
| 3 | `running_status` | `uint8_t` | 上层定义 | 运行状态 |
| 4 | `target_linear_velocity` | `float` | m/s | 目标线速度 |
| 8 | `target_angular_velocity` | `float` | rad/s | 目标角速度 |

`periph_status` 位定义（置 1 表示正常）：

| 位 | 常量 | 含义 |
|---|---|---|
| bit0 | `kPeriphImu` | IMU |
| bit1 | `kPeriphComm0` | 通信口 0（当前 MiniPC USB 串口） |
| bit2 | `kPeriphComm1` | 通信口 1 |
| bit3 | `kPeriphCommSpp` | 蓝牙 SPP |
| bit4 | `kPeriphMotorLeft` | 左电机 |
| bit5 | `kPeriphMotorRight` | 右电机 |
| bit6 | `kPeriphEeprom` | EEPROM（MAGIC 自检通过） |
| bit7 | — | 预留 |

## 3. 下行载荷

### ControlCommand — 控制指令，8 B

| 偏移 | 字段 | 类型 | 单位 | 说明 |
|---:|---|---|---|---|
| 0 | `linear_velocity` | `float` | m/s | 目标线速度 |
| 4 | `angular_velocity` | `float` | rad/s | 目标角速度 |

### LedTest — 点灯测试，1 B

| 偏移 | 字段 | 类型 | 说明 |
|---:|---|---|---|
| 0 | `led_mask` | `uint8_t` | LED 掩码 |

## 4. 已定义但载荷待定的帧

| 值 | 枚举 | 方向 | 说明 |
|---|---|---|---|
| 0x04 | `kQueryRequest` | 下行 | 查询请求，载荷待定 |
| 0x05 | `kQueryResponse` | 上行 | 查询响应，载荷待定 |
| 0x06 | `kParamSetter` | 下行 | 参数设置，载荷待定 |

## 5. 示例

`ControlCommand{linear_velocity = 1.0f, angular_velocity = 2.0f}`：

- `1.0f` 小端 binary32：`00 00 80 3F`
- `2.0f` 小端 binary32：`00 00 00 40`

完整线上帧：

```
A5 01 08 00 00 80 3F 00 00 00 40 4C 37 5A
```

## 6. 兼容性与带宽

- 本版本与旧版 16 位定点载荷（`MotionSensing` 16 B、`OperatingStatus` 8 B、
  `ControlCommand` 4 B）**不兼容**，上下位机需同时更新。
- 115200 8N1 下 100Hz 周期（10 ms）内：下行 14 B，上行 38 B + 18 B = 56 B，
  合计 70 B/周期（约 7.0 kB/s），约占带宽 61%；单帧最长 38 B，约 3.3 ms 发完。
