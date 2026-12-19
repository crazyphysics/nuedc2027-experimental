# locator（平面定位器）

差速底盘的平台无关定位库。当前版本是**两状态航向 KF**：陀螺积分航向（不受轮胎滑移
影响）、编码器积分平移、静止窗口观测陀螺零偏。

本文档是定位模块的**完整记录**：最终模型、配置、API、测试、复现步骤，以及此前所有
尝试过但被放弃的方案与原因。数学推导的正式版本见 [kalman.md](kalman.md)。

---

## 1. 当前最终方案（2026-11-26）

### 1.1 为什么只保留两个状态

实测（详见 §4）表明：

- 编码器对“轮子转了多少”是准确的，但转弯时轮胎与地面滑移，使轮速推算的角速度
  系统性偏大 **20%–80%**，而且随 `|ω|`、方向变化；
- 陀螺在运动中给出准确的车体角速度，只有在零偏；
- 静止时编码器是完美的“零角速度”参考。

因此航向必须来自陀螺，平移来自编码器，零偏只能在静止时观测。位置 `x/y` 由编码器
纵向速度和 KF 航向积分，**不放进 KF 状态**（编码器 `v` 没有第二来源，把它放进状态
只会增加一个不可观测维度）。

状态向量：

```text
x = [ θ , b ]ᵀ          θ: 航向 (rad),  b: 陀螺 Z 轴零偏 (rad/s)
```

### 1.2 两个工作模式

| 模式 | 触发 | 行为 |
|---|---|---|
| M（运动） | 静止检测不成立 | 陀螺 `gz` 作为预测输入积分航向 |
| S（静止） | 编码器 + 陀螺一致性 + 时间去抖 | 冻结航向，用 `gz` 观测零偏 |

**M 模式预测**（零阶保持）：

```text
θ⁻ = θ + (gz - b)·Δt
b⁻ = b

A = [1, -Δt; 0, 1]
Q = diag((σg·Δt)², (σb·Δt)²)
P⁻ = A P Aᵀ + Q
```

**S 模式观测**（不预测）：

```text
z = gz = b + n,   n ~ N(0, R),   R = σg²
H = [0, 1]
```

标准 KF 更新（Joseph 形式，由 `kalman/` 实现）：

```text
r = z - b⁻
S = P_bb + R
K = [P_θb, P_bb]ᵀ / S
x⁺ = x⁻ + K r
P⁺ = (I-KH)P⁻(I-KH)ᵀ + K R Kᵀ
```

**刚进入静止的第一次更新**保留 `P_θb`（顺带修正检测窗口内零偏累积的航向误差）；
**后续更新**把 `P_θb = P_bθ = 0` 后再更新，只动零偏。否则静止时陀螺噪声会通过
交叉协方差让 yaw 持续随机游走（实测约 **0.1°/s**）。

### 1.3 静止判定

**不拿陀螺和 0 比较**（零偏本身未知）。两条证据：

```text
(a) 编码器主证据（独立于陀螺零偏）：
    enc_still = 编码器有效 且 |v| ≤ 0.02 m/s 且 |ω_wheel| ≤ 0.05 rad/s
    —— 轮子原地打滑时 ω 非零，不会误判静止；编码器缺失 → 永不判静止。

(b) 陀螺一致性（用滤波器自身的零偏不确定度）：
    δ = gz - b̂,   P_bb = P(1,1)
    S_test = P_bb + R + σ_allow²
    gyro_consistent = (δ² ≤ χ²₁·S_test) 且 (|δ| ≤ 0.2 rad/s)
    —— 起步时 P_bb 大，检验天然宽松；零偏收敛后变严。
    —— σ_allow = 0.02 rad/s 覆盖运动中零偏的缓慢漂移，避免永远检测不到静止。
    —— 0.2 rad/s 绝对上限防止 P_bb 过大时把外部转动误判为静止。

(c) 时间去抖：
    e += Δt（两条件同时成立且两传感器有效），否则 e = 0
    stationary ⟺ e ≥ 0.5 s
```

### 1.4 陀螺噪声 σg 的动态估计

只在**已确认静止**的拍统计（此时 `g` 的波动就是纯噪声）：

```text
窗口: 最近 100 个静止拍的 g（kalman::SlidingWindowVariance<1,100>，无堆分配）
n ≥ 10:
  s² = 1/(n-1) Σ (g_i - ḡ)²
  σg² ← (1-α)σg² + α s²,  α = 0.05
  σg² ← clamp(σg², σmin², σmax²)
无足够样本时用配置初值
```

估计值从下一拍起用于 `R` 与 `Q`。`σb`（零偏随机游走）保持固定：在线估计 σb 没有
可信观测量，自适应 Q 只会把模型误差吸进零偏（上一版 EKF 的失败模式）。

### 1.5 平移积分

```text
θ_mid = θ_{k-1} + 0.5·wrap(θ_k - θ_{k-1})
x += v·cos(θ_mid)·Δt
y += v·sin(θ_mid)·Δt
```

`v` 为编码器纵向速度；缺失/非有限时按 0 处理。

### 1.6 执行顺序

```text
1. 读编码器 v/ω、IMU g；非有限值跳过对应更新并计数
2. 用 §1.3 判定 s（用上一拍的 b̂、P_bb 与本拍采样）
3. M: Predict(A, u=g, Q)          S: 不预测，z=g, H=[0,1] 更新零偏 + 更新 σg 窗口
4. θ 归一化到 [-π, π)
5. 用 §1.5 积分 x, y
6. 更新 Health 与 Output
```

---

## 2. API

```cpp
class Locator {
public:
    static constexpr int kNoiseWindow = 100;
    static constexpr int kNoiseMinSamples = 10;

    Locator() = default;
    explicit Locator(const sensor::Encoder* encoder, const sensor::Imu* imu = nullptr);
    void SetSources(const sensor::Encoder*, const sensor::Imu*);
    void Init(const Config&);          // 校验失败则不启用
    void Reset();                      // 用当前配置重新初始化（位置清零）
    bool Step(kalman::Scalar dt);      // 真实 dt
    bool Step();                       // 使用 Config::period
    void ApplyInitialGyroBias(kalman::Scalar gyro_bias);

    const StateVector& GetState() const;       // [theta, gyro_bias]
    Output GetOutput() const;                  // px, py, theta, vx, omega, gyro_bias, valid
    const Health& GetHealth() const;           // 含 stationary、bias_updates
    const Config& GetConfig() const;
    bool IsInitialized() const;
    kalman::Scalar GetLastBiasNis() const;     // 诊断，观测本身不设门限
    kalman::Scalar GetEstimatedGyroSigma() const;
};
```

传感器样本（`sensor/types.h`）：

```cpp
struct EncoderSample { float vx, vy, omega; uint32_t timestamp_us; };
// vx: 平移；omega: 只用于静止检测；vy: 不使用
struct ImuSample { float ax, ay, gz; uint32_t timestamp_us; };
// 只使用 gz；ax/ay 不参与
```

传感器绑定是函数指针 + `void*`：`Bind(bool(*)(void*, Sample*), context)`。

---

## 3. Config（`include/locator/position/config.h`）

| 字段 | 默认 | 说明 |
|---|---|---|
| `period` | 0.001 s | `Step()` 无参版本 |
| `initial_state` | `[0, 0]` | `[θ0, b0]` |
| `initial_variance` | `[1e-4, 1e-2]` | θ、零偏初始方差（零偏给大，允许静止学习） |
| `gyro_sigma` | 0.01 rad/s | 噪声估计初值/回退 |
| `gyro_sigma_min/max` | 1e-4 / 0.1 | 动态估计夹紧 |
| `bias_walk_sigma` | 1e-3 | 零偏随机游走（固定） |
| `noise_alpha` | 0.05 | 噪声估计指数平滑 |
| `stationary_linear_threshold` | 0.02 m/s | 静止：线速度 |
| `stationary_angular_threshold` | 0.05 rad/s | 静止：轮速角速度 |
| `stationary_chi2_gate` | 6.63 | 陀螺一致性 χ²(1,99%) |
| `stationary_gyro_allowance` | 0.02 rad/s | 零偏漂移容许量 |
| `stationary_abs_gyro_bound` | 0.2 rad/s | 一致性绝对上限 |
| `stationary_debounce_time` | 0.5 s | 静止确认时间 |

非法配置（周期/噪声/阈值/时间非正或非有限、`min>max`、初值非有限）会使 `Init()` 失败：
`IsInitialized()==false`，`Step()` 返回 false。

## 4. 实测数据（Gazebo，`diff_car_sim`）

### 4.1 轮速推算角速度 vs 车体真实角速度

稳态窗口，`SensorSample.angular`（轮速）与 `angular_velocity_z`（陀螺，已扣静态零偏）：

| v [m/s] | ω_cmd | ω_wheel | ω_body | k = ω_wheel/ω_body |
|---|---|---|---|---|
| 0.3 | +0.2 | 0.200 | 0.134 | 1.50 |
| 0.3 | −0.2 | −0.200 | −0.112 | 1.79 |
| 0.3 | +0.5 | 0.500 | 0.373 | 1.34 |
| 0.3 | −0.5 | −0.500 | −0.394 | 1.27 |
| 0.3 | +1.0 | 1.000 | 0.821 | 1.22 |
| 0.3 | −1.0 | −1.000 | −0.817 | 1.22 |
| 0.6 | +0.5 | 0.500 | 0.399 | 1.25 |
| 0.3 | 0 | 0.000 | ≈0.000 | — |

- 直线：yaw 不漂；
- 转弯：轮速角速度系统性偏大，且随 |ω|、方向变化 → **不是固定比例误差**；
- 正转一圈再反转一圈回不到 0 → 也排除常值偏置。

### 4.2 最终方案验证

| 指标 | 结果 |
|---|---|
| 静止零偏收敛 | −0.0012 rad/s（仿真真值 −0.0011） |
| 静止航向 | 6 s 内保持 −0.1° 不变（无 0.1°/s 漂移） |
| 转弯（v=0.3, ω=0.5）Δyaw 真值 | 0.412 rad |
| 两状态 KF Δyaw | **0.422 rad** |
| 编码器解算 Δyaw | 0.581 rad（1.41×） |
| 路径跟踪 | 正常到终点并停车 |

---

## 5. 演进历史：试过什么、为什么放弃

### 5.1 第一版：7 维自适应 EKF（2026-11-10 ~ 11-18）

状态 `[px, py, θ, vx, vy, ω, bg]`，IMU 加速度作为预测输入，编码器 `[vx, vy, ω]` 与
陀螺 `ω+bg` 作为观测，带自适应 R/Q、三段式 NIS 门限、逐通道隔离。

**问题 1：启动瞬间被 NIS 门限锁死（致命）**

Gazebo `/clock` 粒度 0.1 s（实际 10 Hz），而所有噪声按 1 kHz 假设整定：

- 起步 0.5 m/s²、2 rad/s² 时，编码器 3 维 NIS ≈ 15.4 > 门限 11.345，陀螺 NIS ≈ 199 > 6.635；
- 被拒绝的更新不膨胀 P，`Q=1e-8` 几乎不增长，`k0==k1` 没有降权带；
- 自适应 Q 只作用于 vx/vy，且从 0 爬升需约 100 拍——10 Hz 下约 10 s；
- 表现：指令 ω=−1 rad/s，9 s 只转 2.7°；P 涨大后第 9.4 秒一次性跳 1.22 m。

**修复尝试**：把 P0 改到真实量级（vx/vy 0.25、ω 1.0、bg 1e-2）；硬拒绝时膨胀 P；
Q 按 `dt/period` 缩放并覆盖 ω；逐通道粗差隔离；接入传感器时间戳；控制限幅
（`max_omega` 1→4，保证 `R_min < lookahead`）；诊断日志。

**问题 2：自适应 R 崩溃（第二轮）**

`InnovationNoiseAdapter` 用**去均值方差**做协方差匹配。新息有持续偏差（滑移/模型误差）时
去均值后方差≈0 → R 被压到下限 → P 变小 → 正反馈，陀螺每拍被拒（`rej_gyro` 每秒 +100）。

**修复尝试**：改用二阶原点矩；R 下限设为物理噪声；陀螺默认不做硬拒绝；零偏冻结；
`estimate_gyro_bias=false`；编码器 ω 打滑检测（R 放大到“缺失”）。

**当时的实测**已经发现：仿真陀螺 z ≈0.83 rad/s 时，编码器 angular ≈1.00 rad/s
（约 17% 偏差）——即后来确认的滑移。

**结论**：即使把门限全部拆掉，只要编码器 ω 参与航向、零偏又是在线状态，滑移就会被
吸收或把航向带偏。方案本身不适合这个系统。

### 5.2 第二版：6 维恒定速度 EKF（2026-11-25）

按 [kalman.md](kalman.md) 的旧设计：状态 `[px, py, θ, vx, ω, b]`，编码器左右轮线速度
与陀螺 `ω+b` 作为观测，`Q=G·diag(σa²,σα²,σb²)·Gᵀ`，固定 R/Q，可选门限默认关闭。

**问题**：RViz 中仍能看到航向漂移。静态 bias 与“编码器-陀螺差异”的自由度歧义仍然
存在：滑移差异被解释为零偏，航向跟着轮速走。

**排查过程**：

1. 直线行驶（`angular` 指令恒 0）→ 估计 yaw **不漂**；
2. 正转一圈再反转一圈 → **回不到 0**（排除固定比例/常值偏置）；
3. 扫描 ω=0.2/0.5/1.0、正反、两个速度 → 得到 §4.1 的 `k` 表；
4. 用 `gz model -p` 低频抽查真值：陀螺积分与真实 Δyaw 一致，轮速积分偏大 1.58×。

**结论**：转弯滑移是方向相关的系统性误差，任何固定 R/比例都无法覆盖；只要轮速 ω
进入航向观测，滤波器就会在“ω 变了”和“bias 变了”之间选错。

### 5.3 第三版（过渡）：纯编码器航迹推算

把 IMU/EKF 全部移出运行时，只积分编码器 `linear/angular`。

**结果**：直线正常，转弯航向按滑移比例多转（实测“车转 1 圈、可视化 1.5 圈”），
正反转不对称；静止不漂。确认了“编码器测轮子很准、无滑移假设不成立”。

### 5.4 第四版（当前）：两状态 KF

- 航向只来自陀螺，轮速 ω **只用于静止检测**；
- 位置由编码器 `v` 与 KF 航向积分；
- 静止时冻结航向、观测零偏；
- 陀螺噪声 σg 在静止窗口内动态估计；σb 固定；
- 静止判定用“编码器主证据 + 基于 P_bb 的陀螺一致性 + 时间去抖”。

**设计过程中处理过的两个细节**：

1. **静止判定不能只看陀螺和 0 比较**：零偏本身未知。最终用编码器“轮子不转”作为
   主证据；陀螺只做一致性检验，容许量 `σ_allow` 覆盖零偏漂移，避免自锁。
2. **静止时零偏更新不应持续动航向**：初版让完整的 KF 交叉协方差生效，静止时 yaw 以
   约 0.1°/s 随机游走；改为仅第一次进入静止时允许 θ 修正，之后清零交叉协方差。

---

## 6. 构建与测试

```bash
cd src/shared_packages/module/locator
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4
ctest --test-dir build --output-on-failure     # 23/23
```

测试覆盖：

- 模型/雅可比（theta 由 `gz-b` 积分、bias 保持）；
- 静止零偏收敛；静止航向精确不变；
- 滑移免疫：编码器 ω=1.0、陀螺 gz=0.2 时航向按 0.2 转；
- 平移：v=0.5 → x 每秒 +0.5；
- 轮子原地打滑不判静止；陀螺转动、轮子停时不判静止；
- 动态噪声估计（静止窗口注入已知 σ，收敛并夹紧）；
- 零偏估计初始偏 0.03 时仍能检测静止并收敛；
- 单传感器缺失、非法配置/dt、`ApplyInitialGyroBias`、无堆分配。

作为 ROS 子目录时由 `interact` 的 CMake 引入（`LOCATOR_BUILD_TESTS=OFF`）。

---

## 7. 复现步骤（Gazebo）

```bash
# 1. 构建
cd /media/lyh/Data/Ubuntu/ros_ws/diff_car_control_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select diff_car_control
source install/setup.bash

# 2. 仿真（另开终端）
ros2 launch diff_car_sim diff_car_sim.launch.py

# 3. 可视化（另开终端；use_sim_time 必须为 true）
ros2 launch diff_car_control pose_view.launch.py use_sim_time:=true
```

- RViz：红箭头 = 编码器解算，蓝箭头 = 两状态 KF；转弯时红色会多转，蓝色应与车体一致。
- 静止时蓝箭头不转；`/pose/fused` 的 yaw 在数秒内保持不变。

**静止零偏验证**：

```bash
ros2 run diff_car_control main_control --ros-args \
  -p use_sim_time:=true -p target_speed:=0.0
# 1 Hz 日志应出现：stationary=1 bias≈-0.0011 bias_updates 递增，pose 不变
```

**转弯对比**（注意先停掉其他 `/cmd_vel` 发布者，例如 keyboard_teleop）：

```bash
# 记录真值前后 yaw
gz model -m diff_car -p
# 发布 v=0.3, ω=0.5 约 5 s 后停
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}, angular: {z: 0.5}}"
# 再查一次真值，并与 /pose/encoder、/pose/fused 的 yaw 对比
```

注意：

- 不要高频轮询 `gz model -p`（曾导致 gzserver 崩溃），前后各一次即可；
- 仿真 `/clock` 粒度 0.1 s，节点时钟决定积分；墙钟脚本的积分量会受 RTF（约 0.82）影响；
- 若同时有 `keyboard_teleop` 等节点发布 `/cmd_vel`，实验会被覆盖。

---

## 8. 健康状态与诊断

`GetHealth()`：

| 字段 | 含义 |
|---|---|
| `encoder_bound / imu_bound` | 回调绑定 |
| `finite` | 状态/协方差有限 |
| `stationary` | 最近一拍是否判为静止 |
| `encoder_read_fail / imu_read_fail` | 读取失败计数 |
| `encoder_invalid / imu_invalid` | 样本含 NaN/Inf 被跳过 |
| `bias_updates` | 静止零偏观测次数 |

`GetLastBiasNis()`：最近一次零偏观测的 NIS（观测不设门限，仅诊断）。
`GetEstimatedGyroSigma()`：当前动态估计的陀螺噪声标准差。

## 9. 资源与可移植性

- 固定尺寸 Eigen + 固定长度滑窗，运行期无堆分配（`test_no_alloc` 验证）。
- 无异常、无 RTTI；单线程；不拥有传感器对象。
- `kalman/` 是 vendored 数学库，本模块只使用、不修改。

## 10. 已知限制

1. 无绝对航向，长时间缓慢漂移；只有静止窗口能观测零偏，运动期间零偏不可观测。
2. 陀螺尺度/安装误差未建模，会随转角累积。
3. 编码器纵向滑移会污染 x/y（不影响航向）。
4. 静止判定依赖编码器；编码器故障时保持运动模式（不冻结、不更新零偏）。
5. 阈值/时间去抖是调参点；实车需按噪声与工况整定。
6. 若车在“静止阈值”以下缓慢移动，可能把真实慢速转动当零偏学习。

---

## 11. 历史文档

`ISSUES.md` 与 `FIXES.md`（2026-11-18 的排查记录）的内容已完整概括进本文档
§5.1；原文件已删除，避免与当前实现混淆。
