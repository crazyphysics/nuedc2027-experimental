# path_tracker

纯几何轨迹跟踪器：给定 odom 系下的路径与当前位姿，每个控制周期输出前视曲率 κ，并报告是否跑完。它不做速度规划、限幅、减速或路径平滑，只输出曲率。

## 目录结构

```
src/common/types.h                共享数据类型（Point/Segment/PathShape/Path/Pose）
src/path_tracker/
├── CMakeLists.txt
├── include/path_tracker/
│   ├── segment_geometry.h        单段几何：长度、取点、投影
│   ├── path_cursor.h             遍历游标：虚拟段编号与弧长推进
│   ├── pure_pursuit.h            纯追踪曲率
│   ├── chassis.h                 差速/阿克曼换算（供上层使用）
│   └── tracker.h                 对外接口：Start / Update / state
├── src/
│   ├── segment_geometry.cpp
│   ├── path_cursor.cpp
│   └── tracker.cpp
└── test/                         GoogleTest 单元测试与闭环仿真测试
```

## 坐标与单位约定

- 路径与位姿均在 odom 系，x 前、y 左，yaw 弧度，逆时针为正。
- 圆心角 θ 正值逆时针，调用方保证 |θ| < 2π。
- 前视距离 L_d 沿路径弧长，由调用方每次传入。
- 输入输出全部为 `float` SI 单位（m、rad、rad/s、1/m）。
- **本层不做单位转换，也不做量化压缩；这些在上层处理。**

## 路径语义

类型定义位于 [`src/common/types.h`](../common/types.h)，命名空间 `common`。`Path` 的片段数量在运行时确定：

```cpp
struct Path
{
    std::vector<Segment> segments;
    uint16_t repetition;
    PathShape shape;
};
```

| 字段 | 含义 |
|---|---|
| `segments` | 片段序列，每项 `Point{float x,y}` 与 `float angle`；段 i 从 `segments[i].start` 到 `segments[i+1].start` |
| `shape` | `common::PathShape`：`SinglePass` / `BackTrack` / `Closed` |
| `repetition` | `uint16_t` 重复次数（见下） |

- 段的 `angle` 是从该段起点到终点的圆心角（弧度，正为逆时针）；`|angle| < 1e-4` 按直线处理。
- **三种 shape 的"一次"重复：**
  - `SinglePass`：从 `P_0` 依次走到 `P_{N-1}`，共 `N-1` 段。
  - `Closed`：依次走 `N-1` 段后再从 `P_{N-1}` 闭合回 `P_0`，共 `N` 段；闭合段使用最后一个点的 `angle`。
  - `BackTrack`：正向走完后沿原路反向返回，共 `2(N-1)` 段；反向段的角度为对应正向段角度的相反数。
- **`repetition` 规则：** `SinglePass` 忽略该字段，总是走一趟；`Closed` 与 `BackTrack` 取 `max(repetition, 1)`，即 0 视为 1。
- `SinglePass` 与 `BackTrack` 中，末点的 `angle` 不会被读取（末点之后没有段）——这与 `.path` 文件把末点 angle 存为 0 的约定一致。
- **第一步总是"直线接近起点"**：从 `Start` 传入的位姿位置到 `P_0` 的直线连接构成第 0 个虚拟段。
- **N ≥ 1：** 空路径 `Start` 返回 `false`；`N = 1` 时所有 shape 的路径段数都为 0，只走"去起点的直线"，到达即结束。

## 算法概述

1. **预计算段几何。** `SegmentGeometry` 在构造时一次性算出段类型、弦长、半径、总弧长、圆心与起点极角。直线长度等于弦长；圆弧半径 `R = c / (2 sin(|θ|/2))`，总长 `R|θ|`。
2. **解析投影。** 对当前位姿做点到线/圆弧的投影，直接得到段内弧长 `s` 与距离平方。圆弧投影先把角距归一化到 `[0, 2π)` 再与 `|θ|` 比较，因此 |θ| > π 的大圆心角也正确。
3. **遍历游标。** `PathCursor` 以"接近段 + 路径段"的虚拟段编号推进；`Update` 只在**当前段与下一段**的窗口内比较投影，并保证段内进度只增不减，避免在自交路径上跳到交叉的另一条分支。
4. **弧长前视点。** 拷贝主游标并沿路径推进 `L_d` 弧长得到前视点；越过终点时自然钳制在终点。
5. **纯追踪曲率。** 把前视点变换到车体系得 `(x_l, y_l)`，输出

   κ = 2·y_l / (x_l² + y_l²)

   注意分母是前视点的**实际欧氏距离平方**，而不是 `L_d²`：弧长前视点的直线距离一般不等于 `L_d`，用实际距离才是"恰好经过该点的圆"。正曲率表示左转（逆时针）。
6. **完成判定。** 主游标位于最后一个虚拟段且进度达到段长时，状态置为 `kFinished`。

模块依赖：

```
common/types.h
  └── segment_geometry
        └── path_cursor ──┐
pure_pursuit.h ────────────┴── tracker
chassis.h（独立，供上层换算）
```

运行期路径（`Update`）不分配堆内存：游标与段几何都是值类型，前视点通过拷贝游标求得。

## API 与调用示例

```cpp
#include "common/types.h"
#include "path_tracker/chassis.h"
#include "path_tracker/tracker.h"

common::Path path;
path.segments = {{{0.0f, 0.0f}, 0.0f}, {{5.0f, 0.0f}, 3.14159f}, {{5.0f, 5.0f}, 0.0f}};
path.repetition = 1;
path.shape = common::PathShape::Closed;

const common::Pose pose = {px, py, yaw};

path_tracker::Tracker tracker;
tracker.Start(path, pose);          // 可重复调用以重启

// 每个控制周期：
const float kappa = tracker.Update(pose, lookahead_distance);
if (tracker.state() == path_tracker::TrackerState::kFinished)
{
    // 已完成
}

// 差速底盘：
const float omega = path_tracker::DiffDriveOmega(kappa, v);   // ω = v·κ
// 阿克曼底盘：
const float delta = path_tracker::AckermannSteeringAngle(kappa, wheelbase);  // δ = atan(κL)
```

调用方契约：

- `lookahead_distance > 0`，由调用方保证。
- `Path` 对象在 `Start` 之后、跟踪结束之前必须存活且不被修改（游标仅保存片段数组指针）。
- 不支持倒车，假定 `v ≥ 0`。
- 路径角度满足 `|θ| < 2π`。
- `Start` 可重复调用以重启；重启时以传入位姿的位置重新生成接近段。

## 完成后的行为

进入 `kFinished` 后，`Update` 返回 0 且不改变状态。终点的减速与停止容差由上层负责，本层不做。

## 构建与测试

在 `src/path_tracker` 目录下：

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build
ctest --test-dir build --output-on-failure
```

Sanitizer 构建：

```bash
cmake -S . -B build-asan -DCMAKE_BUILD_TYPE=Debug -DENABLE_SANITIZERS=ON
cmake --build build-asan
ctest --test-dir build-asan --output-on-failure
```

需要 CMake ≥ 3.16、支持 C++17 的编译器与 GoogleTest；不依赖 ROS。CMake 已将 `src/` 加入 include 路径，因此 `#include "common/types.h"` 可直接使用。

## 非目标

本库**不做**：速度规划、限幅、减速、容差停止、路径平滑、全局最近点搜索、重规划、量化/反量化、ROS 接口。
