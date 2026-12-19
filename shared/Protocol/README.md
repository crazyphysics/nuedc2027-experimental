# proto — 车上下位机通信协议

点对点、双向、定长帧的轻量协议库。核心只依赖固定宽度整数、32 位浮点与 `memcpy`，
不使用动态内存、异常、RTTI，可同时用 g++ 与 `arm-none-eabi-g++` 编译。

```
┌──────────┐       UART / USB CDC        ┌──────────┐
│   上位机  │  ------------------------>  │  下位机   │
│  proto   │  <------------------------  │  proto   │
└──────────┘       下行 / 上行            └──────────┘
```

---

## 1. 线上格式

```
| 0xA5 | type(1B) | length(1B) | payload(length B) | crc16 LE(2B) | 0x5A |
```

| 字段 | 长度 | 说明 |
|---|---|---|
| `0xA5` | 1 | 帧头 |
| `type` | 1 | 帧类型，见 `FrameType` |
| `length` | 1 | payload 字节数，0 ~ 255 |
| `payload` | `length` | 业务数据，小端 |
| `crc16` | 2 | CRC-16/MODBUS，低字节在前 |
| `0x5A` | 1 | 帧尾 |

- 原始帧（不含帧头帧尾）= `type + length + payload + crc16`，开销 4 B，**最大 259 B**。
- 线上帧 = 原始帧 + 2 B 标记，**最大 261 B**。
- **CRC 覆盖 `type + length + payload`**（不含帧头帧尾与 CRC 自身）。
- 标准校验：`"123456789"` → `0x4B37`；空输入 → `0xFFFF`。

### 帧类型

| 值 | 枚举 | 方向 | 载荷 |
|---|---|---|---|
| 0x01 | `FrameType::kControlCommand` | 下行（上位机 → 下位机） | `ControlCommand`（8 B） |
| 0x02 | `FrameType::kMotionSensing` | 上行（下位机 → 上位机） | `MotionSensing`（32 B） |
| 0x03 | `FrameType::kOperatingStatus` | 上行 | `OperatingStatus`（12 B） |
| 0x04 | `FrameType::kQueryRequest` | 下行 | 待定 |
| 0x05 | `FrameType::kQueryResponse` | 上行 | 待定 |
| 0x06 | `FrameType::kParamSetter` | 下行 | 待定 |

`kQueryRequest` / `kQueryResponse` / `kParamSetter` 目前**只有帧类型**，
载荷结构体（pid 参数、imu 温度等）待字段确定后按同样规范补充。

---

## 2. 分帧规则

- 只用 `0xA5` / `0x5A` 做边界，**不使用 COBS，不做任何转义**。
- 接收端按 `length` 字段确定帧体长度，因此 payload / CRC 内**允许**出现 `0xA5` / `0x5A`。
- 帧尾错误或 CRC 失败时，解析器从已缓存字节中向后搜索下一个 `0xA5` 并原地重放，
  可自动恢复，包含“坏帧把后一帧开头吞掉”的情况。
- 帧头后紧跟 `0xA5` 视为连续帧头，以最新一个为准。
- 一次 `Feed` 只报告一帧；一个字节块中可能包含 0 个、1 个或多个帧。

---

## 3. API

伞头：

```cpp
#include "protocol.h"   // crc.h + frame.h + payload.h + stream_parser.h
```

### 3.0 两种用法（重要：不要混用）

库提供**高层**和**低层**两组接口，`SerializeFrame` 内部已经调用了 `PackFrame` + `EncodeFrame`：

```
高层（推荐，一步到位）:
  结构体 --SerializeFrame--> 线上帧(A5 ... 5A) --直接发送-->

低层（手动分三步）:
  业务字节 --PackFrame--> 原始帧(type + length + payload + crc)
           --EncodeFrame--> 线上帧(A5 ... 5A)
```

- `SerializeFrame` 的返回值是**完整线上帧**长度（含 `A5` / `5A`），可以直接发送。
- 拿到 `SerializeFrame` 的结果后，**不要**再调用 `PackFrame` / `EncodeFrame`，
  否则会把一整帧当成 payload 再套一层帧。
- `PackFrame` 的 `payload` 参数是**业务载荷字节**（结构体的字节），不是一整帧。
- 低层两步必须使用**不同的缓冲区**；输入输出共用同一块内存属于重叠 `memcpy`，是未定义行为。

### 3.1 常量（`frame.h`）

| 名称 | 值 | 含义 |
|---|---|---|
| `kFrameHead` | `0xA5` | 帧头 |
| `kFrameTail` | `0x5A` | 帧尾 |
| `kMaxPayloadSize` | 255 | payload 上限 |
| `kFrameOverhead` | 4 | `type + length + crc16` |
| `kMaxFrameSize` | 259 | 原始帧上限 |
| `kDelimiterOverhead` | 2 | 帧头 + 帧尾 |
| `kMaxWireSize` | 261 | 线上帧上限 |

### 3.2 组帧 / 拆帧（低层）

```cpp
// 业务字节 → 原始帧（type + length + payload + crc16），不含 0xA5/0x5A。
// 返回原始帧长度 = 4 + length；失败返回 0。
size_t PackFrame(uint8_t type, const uint8_t* payload, uint8_t length,
                 uint8_t* out, size_t out_capacity);

// 校验并拆解原始帧。成功时 *payload 指向 frame 内部，仅用于紧接着 memcpy。
bool UnpackFrame(const uint8_t* frame, size_t frame_length,
                 uint8_t* type, const uint8_t** payload, uint8_t* length);

// 原始帧 → 线上帧（追加帧头帧尾）。返回线上帧长度 = frame_length + 2；失败返回 0。
size_t EncodeFrame(const uint8_t* frame, size_t frame_length,
                   uint8_t* out, size_t out_capacity);
```

注意：

- `PackFrame` 的 `payload` 是**业务载荷**，例如结构体 `memcpy` 出来的 8 / 12 / 32 字节；
  不是带 `A5` / `5A` 的整帧，也不是 `SerializeFrame` 的输出。
- `out` 不得与 `payload` 指向同一块内存。`PackFrame` 内部先写 `out[0]`、`out[1]`，
  再 `memcpy`，重叠时会把已经改写的字节当载荷拷进去。
- `EncodeFrame` 的 `frame` 必须是 `PackFrame` 的输出（原始帧），`out` 也不得与 `frame` 重叠。
- 低层两步的典型写法：`struct → payload 缓冲 → 原始帧缓冲 → 线上帧缓冲`，三块内存分开。

### 3.3 结构体序列化（高层，推荐）

```cpp
template <typename T>
size_t SerializeFrame(FrameType type, const T& message,
                      uint8_t* out, size_t out_capacity);

template <typename T>
bool DeserializePayload(const uint8_t* payload, uint8_t length, T* message);
```

- `SerializeFrame` **一步生成完整线上帧**（`A5 + type + length + payload + crc16 + 5A`），
  返回值是线上帧总长度，可直接交给串口发送；不要再套 `PackFrame` / `EncodeFrame`。
- 输出缓冲至少要 `6 + sizeof(T)` 字节。
- `T` 必须 trivially copyable 且 `sizeof(T) <= 255`（编译期 `static_assert`）。
- 接收端先 `StreamParser::Feed`（或 `UnpackFrame`）校验，再用 `DeserializePayload`
  把 `payload()` 拷到本地结构体；**禁止**把接收缓冲区强转成结构体指针。

正确用法：

```cpp
proto::ControlCommand cmd{};
cmd.linear_velocity = 0.5f;      // m/s
cmd.angular_velocity = 0.2f;     // rad/s

uint8_t wire[proto::kMaxWireSize];
const size_t n = proto::SerializeFrame(
    proto::FrameType::kControlCommand, cmd, wire, sizeof(wire));
// n == 14，wire 已经是 A5 01 08 ... 5A，直接发送即可
uart.TransmitAdd(wire, static_cast<uint16_t>(n));
```

错误用法（会把整帧再套一层，且读写同一缓冲区）：

```cpp
uint8_t buf[256];
auto n = proto::SerializeFrame(proto::FrameType::kControlCommand, cmd,
                               buf, sizeof(buf));
// 错：n 是线上帧长度，不是 payload 长度；buf 里已经是带 A5/5A 的整帧
proto::PackFrame(0x01, buf, n, buf, sizeof(buf));
proto::EncodeFrame(buf, /*...*/, buf, sizeof(buf));
```

### 3.4 流解析器（`stream_parser.h`）

`StreamParser` 保持跨调用状态，因此**一个接收上下文只应创建一个实例并长期复用**；
不要每次回调里新建一个，否则一帧被拆成两次回调时永远拼不起来。

#### 逐字节接口

```cpp
proto::StreamParser parser;

for (每个收到的字节 b)
{
    if (parser.Feed(b))
    {
        // parser.type() / parser.payload() / parser.length()
        // 数据在下一次 Feed 前有效
    }
}
```

#### 批量接口（推荐用于 UART 回调）

```cpp
template <typename Handler>
size_t Feed(const uint8_t* data, size_t length, Handler&& on_frame);
```

- `on_frame` 是任意可调用对象（lambda / 函数对象 / 函数指针），必须能以
  `(uint8_t type, const uint8_t* payload, uint8_t length)` 调用，等价于：

  ```cpp
  void on_frame(uint8_t type, const uint8_t* payload, uint8_t length);
  ```

- 三个参数：
  | 参数 | 含义 |
  |---|---|
  | `type` | 帧类型字节，取值同 `FrameType`（0x01 控制指令 / 0x02 运动传感 / 0x03 运行状态 / 0x04–0x06 查询与参数）。发送端发来未知值时原样传入，不会过滤 |
  | `payload` | 指向解析器内部“本帧 payload 副本”的只读指针。不含 `A5`、`type`、`length`、`crc16`、`5A`；对已知类型长度就是 `sizeof(结构体)`。**只在本次回调内有效**，回调返回后不要保存该指针，下一次 `Feed` 会覆盖同一块缓冲 |
  | `length` | 本帧 payload 字节数（即帧里的 `length` 字段，0–255），不是本次批量喂入的总字节数 |
- 调用时机：只对**帧尾正确且 CRC 校验通过**的完整帧各调用一次，按流中顺序；
  噪声、半帧、校验失败的帧都不会触发。一次 `Feed` 里可能调用 0 次、1 次或多次。
- 返回值：本次调用成功解析的帧数，等于 `on_frame` 被调用的次数。
- `data == nullptr` 或 `length == 0` 时返回 0，不触发回调。
- 回调内不要对同一个解析器再次调用 `Feed`；回调应尽快返回，不要在里面做阻塞 I/O。

用法：

```cpp
g_parser.Feed(data, length,
              [](uint8_t type, const uint8_t* payload, uint8_t len)
{
    if (type == static_cast<uint8_t>(proto::FrameType::kControlCommand))
    {
        proto::ControlCommand cmd{};
        if (proto::DeserializePayload(payload, len, &cmd))
        {
            // 使用 cmd
        }
    }
});
```

`payload()` / 批量回调的 `payload` 都是解析器内部的载荷副本，可以安全地立即
`memcpy` 到本地结构体；下一次 `Feed` 后失效。

#### 性能与带宽

- 115200 8N1 ≈ 11.5 kB/s；100 Hz 周期 10 ms，每周期约 115 B 配额。
- 按本协议，下行 `ControlCommand` 14 B（8 B payload）、上行 `MotionSensing` 38 B（32 B payload）
  + `OperatingStatus` 18 B（12 B payload），双向合计 70 B/周期（≈7.0 kB/s），约占带宽 61%；
  单帧最长 38 B，约 3.3 ms 发完，仍小于 10 ms 周期。
- 解析器无动态分配、无锁、时间有上界；批量接口避免了调用方自己的逐字节循环。
  真正的瓶颈通常是回调里的 `printf` 等阻塞 I/O，应移到缓冲后统一输出。

---

## 4. 发送 / 接收示例

### 发送控制指令（下行）

```cpp
proto::ControlCommand cmd{};
cmd.linear_velocity = 0.5f;     // m/s
cmd.angular_velocity = 0.2f;    // rad/s

uint8_t wire[proto::kMaxWireSize];
const size_t n = proto::SerializeFrame(
    proto::FrameType::kControlCommand, cmd, wire, sizeof(wire));
if (n != 0)
{
    uart.TransmitAdd(wire, static_cast<uint16_t>(n));
}
```

### 接收上行数据

```cpp
static proto::StreamParser g_parser;   // 只在单个接收线程中使用

void OnRx(uint8_t* data, uint16_t length)
{
    for (uint16_t i = 0; i < length; ++i)
    {
        if (!g_parser.Feed(data[i]))
        {
            continue;
        }
        switch (static_cast<proto::FrameType>(g_parser.type()))
        {
        case proto::FrameType::kMotionSensing:
        {
            proto::MotionSensing sensing{};
            if (proto::DeserializePayload(g_parser.payload(),
                                          g_parser.length(), &sensing))
            {
                // 使用传感数据
            }
            break;
        }
        case proto::FrameType::kOperatingStatus:
        {
            proto::OperatingStatus status{};
            if (proto::DeserializePayload(g_parser.payload(),
                                          g_parser.length(), &status))
            {
                // 使用运行状态
            }
            break;
        }
        default:
            break;
        }
    }
}
```

---

## 5. 业务结构体

所有结构体均为 1 字节对齐、小端字节序；物理量直接使用 IEEE 754 单精度浮点
（binary32，4 字节），单位统一为国际单位制，不再使用定点缩放。

### `MotionSensing`（32 B，上行）

| 字段 | 类型 | 单位 |
|---|---|---|
| `encoder_left_velocity` | `float` | m/s，左编码器线速度 |
| `encoder_right_velocity` | `float` | m/s，右编码器线速度 |
| `imu_accel_x` | `float` | m/s²，IMU 加速度 X |
| `imu_accel_y` | `float` | m/s²，IMU 加速度 Y |
| `imu_accel_z` | `float` | m/s²，IMU 加速度 Z |
| `imu_gyro_x` | `float` | rad/s，IMU 角速度 X |
| `imu_gyro_y` | `float` | rad/s，IMU 角速度 Y |
| `imu_gyro_z` | `float` | rad/s，IMU 角速度 Z |

### `OperatingStatus`（12 B，上行）

| 字段 | 类型 | 说明 |
|---|---|---|
| `battery_level` | `uint8_t` | 电池电量，0 ~ 100 |
| `track_status` | `uint8_t` | 循迹状态，语义由上层定义 |
| `periph_status` | `uint8_t` | 外设状态位，见下表 |
| `running_status` | `uint8_t` | 运行状态，语义由上层定义 |
| `target_linear_velocity` | `float` | m/s，目标线速度 |
| `target_angular_velocity` | `float` | rad/s，目标角速度 |

`periph_status` 位定义（置 1 表示对应外设正常）：

| 位 | 常量 | 含义 |
|---|---|---|
| bit0 | `kPeriphImu` | IMU |
| bit1 | `kPeriphComm0` | 通信口 0 |
| bit2 | `kPeriphComm1` | 通信口 1 |
| bit3 | `kPeriphCommSpp` | 蓝牙 SPP 通信 |
| bit4 | `kPeriphMotorLeft` | 左电机 |
| bit5 | `kPeriphMotorRight` | 右电机 |
| bit6 | `kPeriphEeprom` | EEPROM（MAGIC 自检通过） |
| bit7 | — | 预留 |

### `ControlCommand`（8 B，下行）

| 字段 | 类型 | 单位 |
|---|---|---|
| `linear_velocity` | `float` | m/s，目标线速度 |
| `angular_velocity` | `float` | rad/s，目标角速度 |

固定向量（`ControlCommand{linear_velocity=1.0f, angular_velocity=2.0f}`）：
`1.0f` 为 `00 00 80 3F`，`2.0f` 为 `00 00 00 40`（小端 binary32）。

```
A5 01 08 00 00 80 3F 00 00 00 40 4C 37 5A
```

---

## 6. 约束与注意

- **小端**：`frame.h` 内含 `static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__)`。
- **1 字节对齐**：业务结构体使用 `#pragma pack(push, 1)` / `pop`，并固化 `sizeof` / `offsetof` / `sizeof(float) == 4`。
- **浮点格式**：所有 `float` 字段为 IEEE 754 binary32 小端，直接按内存字节 `memcpy` 到线上；
  不支持非 IEEE 754 平台，也不做舍入或限幅。
- **无转义**：payload 中出现 `0xA5/0x5A` 是合法的；依靠 `length` 定界。
- **无超时检测**：本库不提供超时判断，由上层按 2 ms 周期自行实现。
- **无动态内存**：发送路径使用栈上 `kMaxFrameSize` 缓冲；解析器为固定大小对象。
- **单线程使用解析器**：`StreamParser` 无锁，同一实例只应由一个线程/上下文驱动。
- **未定义结构体**：`kQueryRequest` / `kQueryResponse` / `kParamSetter` 仅保留类型值，
  需要时再按同样规范补充。

---

## 7. 构建与测试

```bash
cmake -S . -B build
cmake --build build -j

ctest --test-dir build --output-on-failure
cmake --build build --target protocol_arm_check   # Cortex-M4 编译检查
```

测试覆盖：CRC 标准向量、组帧/拆帧边界、payload 长度 0/1/254/255、标记字节出现在
payload 中、粘包、各类噪声后的重同步、结构体往返与固定字节序向量。

测试用例、步骤与结果见 `test/测试说明.md` 与 `test/测试报告.md`。

---

## 8. 目录

```
protocol/
├── crc.h            # 通用 constexpr CRC（含 Crc16Modbus）
├── frame.h          # 帧常量、FrameType、组帧/拆帧、序列化模板
├── payload.h        # 业务结构体
├── stream_parser.h  # 字节流分帧
├── protocol.h       # 伞头
├── README.md        # 本文档
├── plan.md          # 实现计划
└── .old/            # 旧实现归档（不参与编译）
```
