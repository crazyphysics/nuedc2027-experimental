# 路径记录

## 数据结构

### `Path` 路径

- 定义： 记录不包含速度完整连续轨迹，以及重复次数，路径形状 (`PathShape`)
- 结构： 由多个片段 (`Segment`) 线性组成

### `Segment` 片段

- 定义： 记录一个具体的点以及到下一个点之间的圆弧圆心角值
- 结构： 一个坐标点 (`Point`) 和一个圆弧圆心角 (`angle`)

### `Point` 点

- 定义： 平面内的具体二维坐标
- 结构： 两个 float 值表示 x 和 y 坐标

### `angle` 圆弧圆心角

- 定义： 当前片段 (`Segment`) 中的起点与下一个片段起点之间连线的圆弧对应的圆心角，单次轨迹的末端片段角度会被忽略。
- 结构： 一个 float 变量

## `PathShape` 路径形状

- 定义： 一段路径到片段末尾时继续运行的形状
- 结构： enum class 枚举

## 代码示例

```cpp

#include <cstdint>
#include <vector>

// 点
struct Point
{
    float x;    // x 坐标
    float y;    // y 坐标
};

// 片段
struct Segment
{
    Point start;        // 起始点
    float angle;        // 圆弧圆心角
};

// 路径形状
enum class PathShape : uint16_t
{
    SinglePass = 0, // 单次通过
    BackTrack,      // 折返
    Closed,         // 首尾闭合 
};

// 路径（片段数量在运行时由文件内容确定）
struct Path
{
    std::vector<Segment> segments;  // 路径片段
    uint16_t repetition;            // 重复次数
    PathShape shape;                // 路径形状
};

```

## `.path` 文件内容（磁盘格式）

> 上面的 `Path` / `Segment` / `Point`（float 坐标、float 角度）是逻辑模型；实际写入 `.path` 文件的是量化后的二进制。当前磁盘格式为 **v2**，magic 固定为 4 字节 ASCII `"PATH"`。

### v2 布局（当前版本）

文件为紧凑布局（无对齐填充），多字节字段统一按文件头 `byte_order` 解释。

| 偏移 | 字段 | 类型 | 长度 | 说明 |
|---|---|---|---|---|
| 0 | `magic` | 4 字节 ASCII | 4 | 固定 `PATH` |
| 4 | `byte_order` | uint8 | 1 | 0 = 小端，1 = 大端 |
| 5 | `layout_version` | uint8 | 1 | 固定 2 |
| 6 | `segment_count` | uint16 | 2 | 片段（关键点）数量 N |
| 8 | `quant[x]` | 见下 | 7 | x 的量化描述 |
| 15 | `quant[y]` | 见下 | 7 | y 的量化描述 |
| 22 | `quant[angle]` | 见下 | 7 | angle 的量化描述 |
| 29 | `segments[N]` | 每段 6 字节 | 6N | 每段依次 int16 x、int16 y、int16 angle |
| 29 + 6N | `repetition` | uint16 | 2 | 重复次数 1–65535 |
| 31 + 6N | `shape` | uint16 | 2 | 0=SinglePass，1=BackTrack，2=Closed |

文件总长度 = **33 + 6N** 字节（按固定 x/y/angle 三个 segment 字段计算；若 `format.json` 增加 segment 字段，长度公式需同步变化）。

### 量化描述（每字段 7 字节）

| 相对偏移 | 类型 | 含义 |
|---|---|---|
| 0 | float32 | `max_abs`：满量程对应的物理值（> 0 且有限） |
| 4 | uint16 | `full_scale`：满量程对应的整数（> 0） |
| 6 | uint8 | `exclusive`：0 或 1；为 1 时量化值禁止取到 ±full_scale |

量化换算：

- 编码（浮点 → int16）：`q = clamp(round(v * full_scale / max_abs), -lim, +lim)`，其中 `lim = exclusive ? full_scale - 1 : full_scale`。
- 解码（int16 → 浮点）：`v = q * max_abs / full_scale`。

默认量化参数（`config/format.json`；**v2 文件内嵌值优先**）：

| 字段 | max_abs | full_scale | exclusive | 可表示范围 | 步长 |
|---|---|---|---|---|---|
| x、y | 15.0 | 32767 | 0 | ±15 | ≈0.000458 |
| angle | 360.0 | 32767 | 1 | ±359.989° | ≈0.011° |

- SinglePass / BackTrack：N 个点只有 N−1 段有效，**末点 angle 被忽略，保存时写 0**。
- Closed：N 段有效，末点 angle 连回首点。
- 相邻关键点量化后不得重合（Closed 还要检查末点与首点），否则圆弧无定义。

### v1 旧布局与兼容

| 偏移 | 字段 | 类型 | 长度 |
|---|---|---|---|
| 0 | `magic` | 4 字节 ASCII | 4 |
| 4 | `segment_count` | uint16 | 2 |
| 6 | `segments[N]` | 每段 6 字节 | 6N |
| 6 + 6N | `repetition` | uint16 | 2 |
| 8 + 6N | `shape` | uint16 | 2 |

总长度 = `10 + 6N` 字节。v1 没有字节序与量化描述，多字节字段按小端解释，量化参数取 `format.json`（或默认值）。

识别规则：

1. magic 必须为 `PATH`。
2. 若 `data[4] ∈ {0,1}`、`data[5] == 2`，且按该字节序读出的 N 满足 `len == 33 + 6N`，按 **v2** 解析。
3. 否则按 **v1**：要求 `len == 10 + 6N`（N 按小端读）。
4. 两者都不符则报长度/版本错误。

> v1 文件点数在 512–767 时，`data[4]`/`data[5]` 可能恰好等于 v2 的头部字节；v1 长度 ≡ 4 (mod 6)、v2 长度 ≡ 3 (mod 6)，必须结合长度判定。

保存策略：读取 v1 后重新保存时一律写成 v2。

### 读取顺序

1. 校验前 4 字节为 `PATH`。
2. 读 `byte_order` 与 `layout_version`，按规则识别 v1/v2。
3. 按字节序读 `segment_count`，校验总长度。
4. v2 还要读三个量化描述，校验 `max_abs > 0`、`full_scale > 0`、`exclusive ∈ {0,1}`。
5. 读 N 段原始 int16，按量化参数反量化为浮点。
6. 读 `repetition` 与 `shape`，校验 shape ∈ {0,1,2}。
7. 校验点数下限、相邻点不重合、`|angle| < 360°`。

### 十六进制示例

3 个点、Closed、repetition=2，角度 90° / -45° / 180°（小端、默认量化，共 51 字节）：

```
00000000: 50 41 54 48 00 02 03 00 00 00 70 41 ff 7f 00 00
00000010: 00 70 41 ff 7f 00 00 00 b4 43 ff 7f 01 00 00 00
00000020: 00 00 20 11 11 00 00 00 f0 11 11 11 11 00 40 02
00000030: 00 02 00
```

- `0x00`：`PATH`；`0x04`：byte_order=0（小端）；`0x05`：layout_version=2；`0x06`：segment_count=3。
- `0x08`：x 的量化描述（max_abs=15.0、full_scale=32767、exclusive=0）；`0x0F` 与 `0x16` 分别为 y、angle 的描述（angle 的 exclusive=1）。
- `0x1D` 起为 3 段 int16：`(0, 0, 8192≈90°)`、`(4369≈2.0, 0, -4096=-45°)`、`(4369, 4369, 16384=180°)`。
- `0x2F`：repetition=2；`0x31`：shape=2（Closed）。
