# interact（定位/跟踪胶水层）

差速底盘的平台无关控制胶水层：

```text
陀螺 gz + 编码器 v/ω ──> 两状态 KF 定位 ──> path_tracker ──> actuator ──> 底盘目标
```

- **航向**由陀螺积分（两状态 KF，状态 `[θ, b]`），不受轮胎滑移影响；
- **平移**由编码器纵向速度与 KF 航向积分；
- 静止时冻结航向并观测零偏；
- 跟踪器只输出曲率 κ，速度斜坡与限幅由 `actuator` 完成；
- 纯 C++17，依赖 `locator`、`path_tracker`、`actuator`，不含 ROS/硬件依赖。

## 数据流

```mermaid
flowchart LR
    H["宿主 SetInputs<br/>Chassis + gyro_z"] --> I["Interact::Tick(dt)"]
    I --> L["locator 两状态 KF<br/>陀螺航向 + 编码器平移"]
    L -->|"Pose"| T["path_tracker::Tracker"]
    T -->|"κ"| A["actuator::Actuator"]
    A -->|"linear / angular"| OUT["GetOutputs()"]
    P["SetPath(Path*)"] --> T
    S["SetTargetSpeed"] --> A
```

## API

```cpp
struct Inputs {
    Chassis encoder;      // linear: 编码器纵向速度; angular: 轮速角速度（仅静止检测）
    float gyro_z = 0.0f;  // 陀螺 Z 轴原始读数（含零偏）
};
struct Outputs { Chassis chassis; };
struct Config {
    actuator::Limits actuator;
    float lookahead_distance = 0.5f;
    locator::position::Config locator;   // 两状态 KF 配置（默认值即可）
};

class Interact {
public:
    void SetConfig(const Config&);          // 会重新初始化 locator，中断跟踪
    void SetInputs(const Inputs&);
    void SetTargetSpeed(float);             // 跑完清零，重设路径恢复
    void SetPath(const common::Path*);      // nullptr 清除
    void Tick(float dt);
    const Outputs& GetOutputs() const;
    const common::Pose& GetPose() const;    // 两状态 KF 的位姿
    bool IsTracking() const;
    bool IsFinished() const;
    const locator::position::Locator& GetLocator() const;  // 诊断
};
```

- `Tick(dt)`：`locator_.Step(dt)` → 用输出位姿驱动 `path_tracker` → `actuator`。
- 位姿从 `(0,0,0)` 开始；陀螺缺失时保持航向，编码器缺失时位置保持。
- `SetConfig` 会中断当前跟踪（位姿由 locator 重新初始化）。
- 宿主必须串行调用 `SetInputs`/`Tick`（对象内部无锁）。

## 建议调用频率

`Tick(dt)` 建议 1 kHz；若降频，`dt` 必须等于实际调用周期（例如 100 Hz 传 0.01）。

## 坐标与单位

- 位姿在 `odom` 系：x 前、y 左、yaw 逆时针为正，单位 m / rad。
- 输入/输出速度均为 BODY 系：线速度 m/s、角速度 rad/s。
- 编码器约定：前进 `v > 0`；左转 `ω > 0`。
- 陀螺 `gz` 必须已换算到 BODY 系、单位 rad/s，零偏不扣除。

## 构建与测试

```bash
cd src/shared_packages/interact
cmake -S . -B build && cmake --build build -j4
ctest --test-dir build --output-on-failure
```

测试覆盖：默认输出、速度斜坡、编码器输入推进位姿、**滑移免疫**（编码器 ω=1.0、
陀螺 gz=0.2 时航向按 0.2 转）、路径跟踪、清空/重设路径、非法前视距离、跑完停车、
重新设路径恢复目标速度。

## 说明

- 早期版本曾用 6 维 EKF 融合编码器 ω 与陀螺，转弯滑移被零偏状态吸收导致航向漂移；
  现在轮速 ω **不参与航向估计**，只用于静止检测。
- 平移仍依赖编码器前进距离：纵向滑移会污染 x/y，但不影响航向。
