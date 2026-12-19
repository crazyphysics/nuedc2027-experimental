# 轨迹跟踪器：实施计划

## 0. 开工前结论

没有阻塞性疑问。以下细节已按"最简"原则定好，**不同意请直接否决**：

| # | 决策 | 理由 |
|---|---|---|
| D1 | 纯追踪曲率用 $\kappa=\dfrac{2y_l}{x_l^2+y_l^2}$（实际距离平方），**不是** $2y_l/L_d^2$ | 弧长前视点的欧氏距离不等于 $L_d$，用实际距离才是"恰好过该点的圆" |
| D2 | $N=1$ 时，所有 shape 的路径段数都为 0：只走"去起点的直线"，到达即结束 | 单点没有几何，避免 Closed 退化成零长度段 |
| D3 | 到终点的判据：主游标位于最后一个虚拟段且进度 $\ge$ 段长（投影钳制到 $t=1$） | 不引入容差参数，容差属于上层 |
| D4 | `Update` 仅在 `kRunning` 时计算；Idle/Finished 时返回 `0.0f` 且不改变状态 | 行为明确，不会产生 NaN |
| D5 | 单位转换/量化不在本层。本层输入输出全部 `float` SI（m、rad、rad/s、1/m） | 已指定 |
| D6 | 附带一个极小的底盘换算头文件：$\omega=v\kappa$、$\delta=\arctan(\kappa L)$ | 差速和阿克曼各一个，Tracker 本体仍只输出 $\kappa$ |
| D7 | 测试框架用 GoogleTest（`find_package(GTest REQUIRED)`），纯 CMake，不依赖 ROS | 不引入 ament |
| D8 | 不支持倒车（假设 $v\ge0$），$L_d>0$ 由调用方保证，不加检查 | 属于上层契约 |

---

## 1. 准则（Agent 必须遵守，验收时逐条核对）

**准则 1：先想后写**
1. 规格不明确或自相矛盾时，**停下来提问，不要猜**。
2. 存在多种理解时，列出选项让用户选，不替用户决定。
3. 发现更简单的方案时主动说出来，必要时反驳本计划。

**准则 2：简单优先**
1. 不实现未被要求的功能。
2. 只用一次的代码不建抽象层。
3. 不加没人要求的"灵活性/可配置性"，不做虚基类、模板策略。
4. 不为不可能发生的异常做处理。判据：资深工程师是否会说"太复杂"，若是就删。

**准则 3：精确修改**
1. 只改被要求改的。
2. 匹配既有风格。
3. 发现无关问题只提一句，不动手。
4. 因自己改动而变成无用的代码，必须自己清理。

**编码规范**
- C++17，Allman 大括号风格，Google 命名：类型/函数 `CamelCase`，变量 `snake_case`，成员变量尾下划线 `name_`，常量 `kName`。
- 实现较长用 `.h` + `.cpp`；极精简的用仅头文件。
- 运行期路径（`Update`）**零堆分配**，不用异常、不用 RTTI，浮点三角函数使用 `float` 重载。

---

## 2. 范围与非目标

**做：** 给定 odom 系下的路径与位姿，每周期输出前视曲率 $\kappa$，并报告是否跑完。

**不做：** 速度规划、限幅、减速、容差停止、路径平滑、全局最近点搜索、重规划、量化/反量化、ROS 接口。

---

## 3. 约定

- 坐标系：路径与位姿均在 odom 系，x 前、y 左，yaw 弧度，逆时针为正。
- 圆心角 $\theta$：**正值逆时针**，约定 $|\theta|<2\pi$。
- 前视距离 $L_d$：沿路径**弧长**，由调用方每次传入。
- 数据类型沿用给定定义：`Point{float x,y}`、`Segment{Point start; float angle}`、`PathShape`、`Path{segments, repetition, shape}`，并新增 `Pose{float px, py, yaw}`。
- 常量：`kAngleEpsilon=1e-4f`（$|\theta|$ 小于它按直线）、`kMinChord=1e-6f`（弦长小于它按零长度段）、`kMinDistanceSq=1e-12f`。

---

## 4. 目录与文件

```
path_tracker/
├── CMakeLists.txt
├── README.md
├── include/path_tracker/
│   ├── types.h              # Point/Segment/PathShape/Path/Pose        (仅头)
│   ├── segment_geometry.h
│   ├── path_cursor.h
│   ├── pure_pursuit.h       #                                          (仅头)
│   ├── tracker.h
│   └── chassis.h            # 差速 ω、阿克曼 δ 换算                      (仅头)
├── src/
│   ├── segment_geometry.cpp
│   ├── path_cursor.cpp
│   └── tracker.cpp
└── test/
    ├── test_segment_geometry.cpp
    ├── test_path_cursor.cpp
    ├── test_pure_pursuit_chassis.cpp
    └── test_tracker.cpp
```

库目标 `path_tracker`（静态库），命名空间 `path_tracker`。头文件使用 `#ifndef PATH_TRACKER_XXX_H_` 守卫。

---

## 5. 模块规格

### 5.1 SegmentGeometry（单段几何，值类型）

构造 `SegmentGeometry(Point start, Point end, float theta)`，构造时一次性算好全部量。

**构造逻辑：**
- 弦长 $c=\lVert end-start\rVert$。
- 若 $c<$ `kMinChord`：零长度直线段，长度 0（忽略 $\theta$）。
- 否则若 $|\theta|<$ `kAngleEpsilon`：直线，长度 $c$。
- 否则圆弧：

$$R=\frac{c}{2\sin(|\theta|/2)},\quad s_{\text{total}}=R|\theta|,\quad C=M+\operatorname{sgn}(\theta)\,R\cos\!\Big(\frac{|\theta|}{2}\Big)\,\mathbf n$$

其中 $M$ 为弦中点，$\mathbf n=(-d_y,d_x)/c$ 为弦方向 $d=end-start$ 的左法向。$|\theta|>\pi$ 时 $\cos$ 为负，圆心自动翻到另一侧，**无需特判**。起点极角 $\varphi_0=\operatorname{atan2}(start-C)$。

**接口：**
```cpp
struct Projection { float s; float distance_sq; };   // s: 段内弧长，distance_sq: 到最近点的距离平方
float Length() const;
Point PointAt(float s) const;           // s 钳制到 [0, Length()]
Projection Project(Point p) const;
```

**PointAt：**
- 直线：`start + (s/c)·d`。
- 圆弧：角度 $\varphi=\varphi_0+\operatorname{sgn}(\theta)\,s/R$，点 $=C+R(\cos\varphi,\sin\varphi)$。

**Project：**
- 零长度段：返回 `s=0`，`distance_sq` 为到该点的距离平方（**不得除零**）。
- 直线：$t=\mathrm{clip}\!\big(\frac{(p-start)\cdot d}{c^2},0,1\big)$。
- 圆弧：
  1. $a=\big(\operatorname{atan2}(p-C)-\varphi_0\big)\cdot\operatorname{sgn}(\theta)$，归一化到 $[0,2\pi)$。
  2. 若 $a\le|\theta|$：$t=a/|\theta|$。
  3. 否则比较 $a-|\theta|$（到终点的角距）与 $2\pi-a$（到起点的角距）：前者更小取 $t=1$，否则取 $t=0$。
  4. 不使用 `atan2` 的 $(-\pi,\pi]$ 直接结果做判断，避免大圆心角出错。
- 统一输出：$s=t\cdot$`Length()`（$t=1$ 时 $s$ **必须严格等于** `Length()`，供终点判据使用），`distance_sq` 为 $p$ 到 `PointAt(s)` 的距离平方。

### 5.2 PathCursor（遍历游标，值类型）

只持有 `const Path*`、`Point approach_start`、当前虚拟段号 $g$（`uint64_t`）、段内进度 $s$、当前段的 `SegmentGeometry` 缓存。拷贝开销很小，**前视点 = 拷贝游标后 `Advance`**。

**虚拟段编号：** $g=0$ 是"接近段"，直线 `approach_start → P_0`。$g\ge1$ 为路径段，令 $q=g-1$。

设 $N$ 为点数，有效重复数 $r$：SinglePass 取 1，其余取 $\max(\text{repetition},1)$。每圈段数 $L$：

| shape | $N\ge2$ | $N=1$ |
|---|---|---|
| SinglePass | $N-1$ | 0 |
| Closed | $N$ | 0 |
| BackTrack | $2(N-1)$ | 0 |

总虚拟段数 $G=1+r\cdot L$（`uint64_t`，防溢出）。

**路径段映射**，$u=q \bmod L$，$M=N-1$：

| 情形 | 起点 | 终点 | 圆心角 |
|---|---|---|---|
| 正向（SinglePass 全部；BackTrack 的 $u<M$；Closed 的 $u<N-1$） | $P_u$ | $P_{u+1}$ | $\theta_u$ |
| Closed 的 $u=N-1$（闭合段） | $P_{N-1}$ | $P_0$ | $\theta_{N-1}$（末段角度在此生效） |
| BackTrack 的 $u\ge M$（反向） | $P_{j+1}$，$j=2M-1-u$ | $P_j$ | $-\theta_j$ |

SinglePass 与 BackTrack 中，末点的 `angle` 永不被读取。

**接口：**
```cpp
PathCursor(const Path& path, Point approach_start);   // 要求 path.segments 非空
const SegmentGeometry& Current() const;
float Offset() const;                // 当前段内进度
bool HasNext() const;                // g < G-1
SegmentGeometry Next() const;        // 第 g+1 段的几何（仅 HasNext 时调用）
void NextSegment(float offset);      // g++，重建几何，进度设为 offset
void SetOffset(float s);             // 钳制到 [0, 当前段长]
void Advance(float ds);              // ds >= 0
bool AtEnd() const;                  // g == G-1 且 Offset() >= Current().Length()
```

**Advance(ds)：** `s += ds`；当 `s > 段长` 且存在下一段，则 `s -= 段长; g++; 重建几何`，循环；若已是最后一段且 `s > 段长`，`s = 段长`。零长度段自然被循环穿过。

### 5.3 PurePursuit（仅头，纯函数）

```cpp
float PurePursuitCurvature(const Pose& pose, Point target);
```
- $\Delta=target-(p_x,p_y)$，车体系：$x_l=\cos\psi\,\Delta_x+\sin\psi\,\Delta_y$，$y_l=-\sin\psi\,\Delta_x+\cos\psi\,\Delta_y$。
- $d^2=x_l^2+y_l^2$。若 $d^2<$ `kMinDistanceSq` 返回 0，否则返回 $2y_l/d^2$。
- 正曲率表示向左（逆时针）。

### 5.4 Chassis（仅头）

```cpp
float DiffDriveOmega(float kappa, float v);          // ω = v·κ
float AckermannSteeringAngle(float kappa, float wheelbase);   // δ = atan(κ·L)
```

### 5.5 Tracker

```cpp
enum class TrackerState { kIdle, kRunning, kFinished };

class Tracker
{
public:
    bool Start(const Path& path, const Pose& pose);
    float Update(const Pose& pose, float lookahead_distance);
    TrackerState state() const;
private:
    // const Path* path_; PathCursor cursor_（用 std::optional 或"无效态"方式持有，禁止堆分配）; TrackerState state_
};
```

**Start：**
- `path.segments.empty()`：置 `kIdle`，返回 `false`。
- 否则以 `pose` 的位置为 `approach_start` 构造游标，置 `kRunning`，返回 `true`。再次 `Start` 即重启。
- Tracker 只保存 `Path` 的指针，调用方保证其在运行期间存活且不被修改。

**Update（仅 `kRunning` 时执行，否则返回 0，见 D4）：**

1. **推进主游标**（窗口仅当前段与下一段，进度只增不减）：
   ```
   loop:
       proj = cursor.Current().Project(p)
       if cursor.HasNext():
           next_proj = cursor.Next().Project(p)
           if proj.s >= cursor.Current().Length() or next_proj.distance_sq <= proj.distance_sq:
               cursor.NextSegment(next_proj.s); continue
       cursor.SetOffset(max(cursor.Offset(), proj.s)); break
   ```
2. 若 `cursor.AtEnd()`：`state_ = kFinished`（本次调用仍照常计算并返回 $\kappa$）。
3. **前视点：** 拷贝游标，`Advance(lookahead_distance)`，取 `copy.Current().PointAt(copy.Offset())`。越过终点时自然钳制在终点。
4. 返回 `PurePursuitCurvature(pose, 前视点)`。

---

## 6. 测试规格（Agent 必须全部实现并通过）

浮点容差：几何单测 `1e-4`，涉及圆弧或闭环 `1e-3`。

**6.1 SegmentGeometry**
1. 直线 $(0,0)\to(3,4)$，$\theta=0$：长度 5；`PointAt(2.5)=(1.5,2)`；`Project((3,0))` 得 $s=1.8$、`distance_sq=5.76`；`Project((6,8))` 得 $s=5$；`Project((-1,0))` 得 $s=0$。
2. 四分之一圆 CCW：$(1,0)\to(0,1)$，$\theta=\pi/2$：长度 $\pi/2$；`PointAt` 的所有点到原点距离为 1；`PointAt(π/4)=(√2/2,√2/2)`；`Project((2,0))` 得 $s=0$。
3. 四分之一圆 CW：$(0,1)\to(1,0)$，$\theta=-\pi/2$：`PointAt(L/2)=(√2/2,√2/2)`，各点到原点距离为 1。
4. 大圆心角：$(1,0)\to(0,-1)$，$\theta=3\pi/2$：长度 $3\pi/2$，各点到原点距离为 1；`Project(2(cos225°,sin225°))` 的 $s/L=225/270$；`Project(2(cos300°,sin300°))` 钳制到 $s=L$（离终点 30°，离起点 60°）。
5. $\theta=10^{-5}$ 按直线：长度等于弦长。
6. 零弦长（起终点相同，$\theta$ 任意）：长度 0；`Project` 不产生 NaN，$s=0$。
7. 弧长一致性：随机若干 $(c,\theta)$，长度等于 $R|\theta|$。

**6.2 PathCursor**（取 $P=(0,0),(1,0),(1,1)$，各角度 0，末点角度设为 1.0 以验证被忽略）
1. SinglePass，接近起点 $(-1,0)$：$G=3$；`Advance(1.5)` 到 $g=1$、$s=0.5$、点 $(0.5,0)$；`Advance(3.5)` 后 `AtEnd()` 为真，点为 $(1,1)$。
2. SinglePass 的 `repetition=5` 与 `=1` 行为完全相同。
3. BackTrack，`repetition=1`，接近起点取 $(0,0)$（接近段长 0）：总长 4；`Advance(2.5)` 点 $(1,0.5)$；`Advance(3.5)` 点 $(0.5,0)$；`Advance(4)` 点 $(0,0)$ 且 `AtEnd()`。
4. BackTrack，`repetition=2`：总长 8；`Advance(4)` 后点为 $(0,0)$，且 `AtEnd()` 为假。
5. BackTrack 反向弧：点 $(1,0),(0,1)$，角度 $\pi/2$：反向段中点到原点距离为 1，位于 $(√2/2,√2/2)$。
6. Closed 方形 $(0,0),(1,0),(1,1),(0,1)$，`repetition=2`，接近点 $(0,0)$：总长 8；`Advance(3.5)` 点 $(0,0.5)$（闭合段）；`Advance(4.5)` 点 $(0.5,0)$。
7. Closed 圆：点 $(1,0),(-1,0)$，角度均为 $\pi$：`Advance(π/2)` 点 $(0,1)$；`Advance(3π/2)` 点 $(0,-1)$。
8. `repetition=0` 与 `=1` 行为相同（Closed 与 BackTrack 各测一次）。
9. $N=1$：接近段耗尽后即 `AtEnd()`。
10. `Advance` 超过总长：点钳制在终点，不越界。

**6.3 PurePursuit 与 Chassis**
1. 位姿 $(0,0,0)$：目标 $(1,1)$ 得 $\kappa=1$；目标 $(1,-1)$ 得 $-1$；目标 $(5,0)$ 得 0。
2. 位姿 $(0,0,\pi/2)$，目标 $(-1,1)$：$\kappa=1$。
3. 圆一致性：位姿 $(2,0,\pi/2)$，目标 $(0,2)$：$\kappa=0.5$。
4. 目标与车重合：返回 0。
5. `DiffDriveOmega(0.5, 2)=1`；`AckermannSteeringAngle(0.5, 2)=π/4`。

**6.4 Tracker**（闭环仿真用单轮车模型：$x\mathrel{+}=v\cos\psi\,dt$，$y\mathrel{+}=v\sin\psi\,dt$，$\psi\mathrel{+}=v\kappa\,dt$；$v=1$，$dt=0.01$，$L_d=0.5$，除非另行说明）
1. **N=0：** `Start` 返回 `false`，`state()==kIdle`，`Update` 返回 0。
2. **Start 前/Finished 后：** `Update` 返回 0，状态不变。
3. **直线收敛：** 路径 $(0,0)\to(10,0)$，起始位姿 $(0,1,0)$：$x>5$ 之后 $|y|<0.05$；30 s 内 `kFinished`。
4. **闭合圆：** 点 $(5,0),(-5,0)$，角度均为 $\pi$，Closed，`repetition=1`，起始位姿 $(5,0,\pi/2)$：运行中位置到原点距离的平均偏差 $<0.05$；40 s 内 `kFinished`。
5. **远离起点接近：** SinglePass $(0,0)\to(5,0)$，起始位姿 $(-3,2,0)$：60 s 内 `kFinished`。
6. **窗口防误跳（领结形自交）：** Closed 路径 $(0,0),(2,2),(2,0),(0,2)$，各角度 0。`Start` 位姿 $(0,0,\pi/4)$，随后 `Update` 位姿 $(1,1,\pi/4)$、$L_d=0.5$：$|\kappa|<10^{-3}$（若误跳到交叉的另一条对角线，$\kappa$ 会明显非零）。
7. **重启：** 跑完后再 `Start` 同一路径，状态回到 `kRunning`，并能再次跑完。

---

## 7. 实施步骤与验收闸门

每一步完成后必须满足闸门才可进入下一步，**任一闸门失败则修复，不得跳过**。

| 步骤 | 内容 | 闸门 |
|---|---|---|
| S1 | `CMakeLists.txt`、`types.h`、空测试可编译 | 配置与构建成功 |
| S2 | `SegmentGeometry` + 6.1 | 6.1 全绿 |
| S3 | `PathCursor` + 6.2 | 6.2 全绿 |
| S4 | `pure_pursuit.h`、`chassis.h` + 6.3 | 6.3 全绿 |
| S5 | `Tracker` + 6.4 | 6.4 全绿 |
| S6 | 全量回归 + 清理 + README | 见第 8 节清单 |

**构建与测试命令：**
```
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build
ctest --test-dir build --output-on-failure
```
CMake 要求：`cmake_minimum_required(VERSION 3.16)`，C++17，GNU/Clang 下加 `-Wall -Wextra -Wpedantic -Werror`，并提供 `-DENABLE_SANITIZERS=ON` 选项（`-fsanitize=address,undefined`）。**S6 必须额外用该选项完整跑一遍。**

---

## 8. 交付检查清单（Agent 自查，全部满足才算完成）

- [ ] 6.1 到 6.4 全部实现且通过，普通构建与 Sanitizer 构建都无警告、无报错。
- [ ] `Update` 调用路径中没有 `new`、`std::vector` 构造或拷贝、异常。可 grep 核对。
- [ ] 没有第 2 节"不做"清单中的任何功能，没有虚函数，没有为单次使用而建的抽象。
- [ ] 命名与 Allman 风格符合第 1 节。
- [ ] 没有修改用户给定的 `Point/Segment/PathShape/Path` 字段定义。
- [ ] 过程中遇到的无关问题只在最终报告里提了一句，没有顺手改。
- [ ] 若中途遇到规格模糊，是**停下来提问**而不是自行假设。
- [ ] README 已按第 9 节完成。

---

## 9. README 要求

用中文，包含以下章节，篇幅适中，不写营销话术：

1. **简介**：一句话说明这是做什么的，以及它是纯几何追踪器、只输出曲率 $\kappa$。
2. **设计准则**：原样写出第 1 节的三条准则与编码规范。
3. **坐标与单位约定**：第 3 节内容，强调"不做单位转换，量化压缩在上层处理"。
4. **路径语义**：`Path` 各字段、$\theta$ 符号、三种 shape 的"一次"定义、`repetition` 规则（SinglePass 忽略；0 视为 1）、Closed 末段角度的作用、$N=1$ 与 $N=0$ 的行为、"第一步是直线接近起点"。
5. **算法概述**：预计算段几何、解析投影（窗口为当前段与下一段、进度只增不减）、弧长推进前视点、$\kappa$ 公式（含 D1 说明）、模块依赖图。
6. **API 与调用示例**：`Start`/`Update`/`state()`；上层如何用 $\kappa$ 与自己的 $v$ 算 $\omega$ 或 $\delta$（`chassis.h`）；调用方契约（$L_d>0$、`Path` 生命周期、不倒车、$|\theta|<2\pi$）。
7. **完成后的行为**：`kFinished` 后 `Update` 返回 0，终点减速与容差由上层负责。
8. **构建与测试**：第 7 节命令与 Sanitizer 选项。
9. **非目标**：第 2 节清单。
