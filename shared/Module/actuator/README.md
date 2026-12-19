# actuator

差速底盘执行器：接收跟踪器给出的曲率 κ 和目标线速度，经加速度限幅的斜坡规划后，输出可直接下发给底盘的线速度与角速度目标 `{linear, angular}`。

它不包含 path_tracker，κ 通过 setter 传入；只依赖标准库。

## 目录结构

```text
actuator/
├── CMakeLists.txt
├── README.md
├── demand.md
├── include/actuator/
│   ├── speed_planner.h    线速度斜坡规划
│   └── actuator.h         执行器对外接口
├── src/
│   ├── speed_planner.cpp
│   └── actuator.cpp
└── test/
    ├── CMakeLists.txt
    ├── test_speed_planner.cpp
    └── test_actuator.cpp
```

## 算法

1. **线速度斜坡。** 目标速度先夹到 `[min_speed, max_speed]`；每拍按最大加速度/减速度逼近，不做时间解析式：
   `v += clamp(target - v, -max_deceleration·dt, +max_acceleration·dt)`。
2. **角速度。** 差速底盘 `ω_target = v · κ`，先夹到 `±max_omega`，再按 `max_omega_acceleration` 做角加速度限幅的斜坡。
3. **输出。** 每拍返回斜坡后的 `{linear, angular}`；到达目标后保持不变。
4. **非法输入。** 非有限的目标速度/曲率按 0 处理；非有限的限值保留旧值；负的限值按 0；`min_speed > max_speed` 时取 `max_speed`。任何外部输入都不会原样输出。

运行期不做堆分配、不使用异常/RTTI。

## API

```cpp
#include "actuator/actuator.h"

actuator::Actuator actuator;   // 使用保守默认限值

actuator::Limits limits;
limits.max_speed = 0.8f;               // m/s
limits.max_acceleration = 0.6f;        // m/s²
limits.max_deceleration = 1.2f;        // m/s²
limits.max_omega = 1.5f;               // rad/s
limits.max_omega_acceleration = 3.0f;  // rad/s²
actuator.SetLimits(limits);

actuator.SetTargetSpeed(0.5f);   // m/s，外部可随时改
actuator.SetCurvature(kappa);    // 1/m，来自 path_tracker 的 Update()
const actuator::Targets targets = actuator.Update(dt);
// targets.linear -> 底盘线速度；targets.angular -> 底盘角速度
```

| 接口 | 说明 |
|---|---|
| `SetLimits(const Limits&)` | 设置全部限值，非法字段消毒 |
| `SetTargetSpeed(float)` | 目标线速度，夹到限值范围 |
| `SetCurvature(float)` | 跟踪器输出的 κ（1/m），非有限按 0 |
| `Update(float dt)` | 推进一拍，返回 `{linear, angular}` |
| `current()` | 最近一次输出 |

默认限值：

| 字段 | 默认值 |
|---|---|
| `min_speed` | 0 m/s |
| `max_speed` | 0.5 m/s |
| `max_acceleration` | 0.5 m/s² |
| `max_deceleration` | 1.0 m/s² |
| `max_omega` | 1.0 rad/s |
| `max_omega_acceleration` | 2.0 rad/s² |

`SpeedPlanner` 也可单独使用，见 [include/actuator/speed_planner.h](include/actuator/speed_planner.h)；其 `Update` 非法 `dt` 时保持当前速度。

## 与跟踪器配合

两库互不包含，只在业务层串联：

```cpp
const float kappa = tracker.Update(pose, lookahead);
actuator.SetTargetSpeed(desired_speed);
actuator.SetCurvature(kappa);
const actuator::Targets targets = actuator.Update(dt);
```

## 构建与测试

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build -j4
ctest --test-dir build --output-on-failure
```

- 关闭测试：`-DACTUATOR_BUILD_TESTS=OFF`（此时不依赖 GoogleTest）。
- 测试覆盖：线速度加速/减速斜坡、目标夹紧、NaN/Inf 目标、非法 dt、限值消毒、限值收紧后的即时夹紧、ω = v·κ、最大角速度夹紧、角加速度斜坡、非法 κ 与非法 ω 限值。

## 非目标

- 不做电机电流/编码器闭环，也不做通信协议。
- 不做位置或航向闭环、不做速度的时间解析规划。
- 不依赖 path_tracker；κ 由调用方传入。
