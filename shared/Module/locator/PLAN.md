# 平面定位库实现计划（Adaptive EKF）

> 状态：**已审阅并实现**（审阅意见与实现结果见第 14 节）
> 算法依据：[kalman.md](kalman.md)
> 本文档在实现完成后仍然保留，不删除。

---

## 1. 目标、交付物与硬约束

### 1.1 目标

把 [kalman.md](kalman.md) 中的七维状态自适应 EKF 实现为一个分层的、可移植的 C++ 库：

- **kalman/**：纯数学层。通用 EKF、固定长度滑窗统计、新息噪声自适应、NIS 计算与门限。
- **sensor/**：传感器读取包装层。只定义样本类型和"读函数指针"，不包含任何具体硬件、总线、寄存器操作。
- **position/**：平面定位层。定义七维运动模型、观测矩阵、参数配置，组合 kalman/ 与 sensor/ 完成融合。

### 1.2 非目标（第一版不做）

- 绝对位置/绝对航向修正（无 GPS、视觉、磁力计、UWB）。
- 打滑模型、轮地摩擦模型、腿式里程计模型。
- 九维状态（加速度计零偏）扩展；留出接口，后续可加。
- ROS、RTOS、线程、锁、文件、日志、通信。
- 具体 IMU/编码器驱动（由使用方以回调注入）。

### 1.3 硬约束

| 约束 | 落实方式 |
|---|---|
| 不依赖具体硬件 | sensor/ 只保存函数指针 + `void*` 上下文；定位库从不直接访问外设 |
| 无动态分配 | 只用 Eigen 固定尺寸矩阵、`std::array`；禁用 `std::vector` / `std::function` / `new` / 动态尺寸 Eigen 类型 |
| 无平台依赖 | 只使用 C++ 标准库与 Eigen；不包含 HAL、CMSIS、ROS 头文件 |
| 无异常、无 RTTI | 编译选项 `-fno-exceptions -fno-rtti` 下可用；错误通过返回值/状态位表达 |
| 单线程调用 | 库内部不加锁；由使用方保证同一实例只在一个上下文调用 |
| 代码风格 | Google Style + Allman 大括号，命名参考 `User/Module/Leg` |
| C++ 标准 | C++17 起（不使用 C++20 指定初始化器，便于旧工具链） |

### 1.4 依赖方向（禁止反向包含）

```text
position/  ──►  kalman/   （Eigen + 标准库）
     │
     └────────►  sensor/   （仅标准库）

kalman/  不得包含 sensor/、position/
sensor/  不得包含 kalman/、position/
```

---

## 2. 算法基线（与 kalman.md 对齐）

### 2.1 坐标系与符号

- ODOM：原点为初始位置，X 为初始前进方向，Y 为初始左侧，θ 逆时针为正。
- BODY：X 前进，Y 左侧，Z 向上。
- 单位统一为 SI：m、m/s、rad、rad/s、m/s²、s。
- `θ` 输出范围 `[-π, π)`，每次更新后归一化。

### 2.2 状态、输入、观测

状态（7 维，顺序固定）：

```text
x = [ px, py, theta, vx, vy, omega, bg ]^T
     0   1    2      3   4    5      6

px, py : ODOM 位置 (m)
theta  : ODOM 相对 BODY 的航向 (rad)
vx, vy : BODY 速度 (m/s)
omega  : BODY 角速度 (rad/s)
bg     : 陀螺仪 Z 轴零偏 (rad/s)
```

过程输入：`u = [ax, ay]^T`（BODY 平面加速度，已重力补偿、已去安装杆臂、未去加速度零偏）。
观测量：
- 编码器：`z_e = [vx_e, vy_e, omega_e]^T`
- 陀螺仪：`z_g = gz`（含零偏）

### 2.3 预测方程（一阶欧拉，与 kalman.md 一致）

```text
px'    = px    + dt * ( vx * cos(theta) - vy * sin(theta) )
py'    = py    + dt * ( vx * sin(theta) + vy * cos(theta) )
theta' = theta + dt * omega
vx'    = vx    + dt * ( ax + omega * vy )
vy'    = vy    + dt * ( ay - omega * vx )
omega' = omega
bg'    = bg
```

### 2.4 状态转移雅可比 F

记 `s = sin(theta), c = cos(theta)`，在当前状态处求值：

```text
F = [ 1  0  -dt(vx*s + vy*c)   dt*c   -dt*s   0        0 ]
    [ 0  1   dt(vx*c - vy*s)   dt*s    dt*c   0        0 ]
    [ 0  0   1                 0       0      dt       0 ]
    [ 0  0   0                 1       0      dt*vy    0 ]
    [ 0  0   0                 0       1     -dt*vx    0 ]
    [ 0  0   0                 0       0      1        0 ]
    [ 0  0   0                 0       0      0        1 ]
```

雅可比由 `position::MotionModel::Jacobian()` 给出并写入 kalman 层的 EKF，不在通用 EKF 中硬编码。

### 2.5 观测模型

```text
编码器  H_e (3x7) = [ 0 0 0 1 0 0 0 ]
                    [ 0 0 0 0 1 0 0 ]
                    [ 0 0 0 0 0 1 0 ]

陀螺仪  H_g (1x7) = [ 0 0 0 0 0 1 1 ]
```

加速度计**只作为预测输入**，不再作为观测量，避免信息重复使用。

### 2.6 过程噪声 Q

第一版按 kalman.md 的简化形式：

```text
G  = [0 0; 0 0; 0 0; 1 0; 0 1; 0 0; 0 0]      (7x2)
Gd = dt * G
Qa = Gd * diag(sigma_ax^2, sigma_ay^2) * Gd^T

Q  = Qa + diag(q_px, q_py, q_theta, q_vx, q_vy, q_omega, q_bg)
```

其中 `q_px ... q_bg` 来自配置；`q_vx / q_vy` 在自适应模式下由加速度滑窗方差估计覆盖（见 2.8）。

### 2.7 观测噪声 R

```text
R_e = diag(sigma_vx_e^2, sigma_vy_e^2, sigma_omega_e^2)   (3x3)
R_g = sigma_g^2                                            (1x1)
```

先使用对角阵；暂不引入通道间相关项。

### 2.8 更新与自适应

更新阶段使用 Joseph 形式，保证协方差对称正定：

```text
r = z - H x-
S = H P- H^T + R
K = P- H^T S^-1
x = x- + K r
P = (I - K H) P- (I - K H)^T + K R K^T
theta = wrap(theta)
```

**R 自适应（主依据：新息协方差匹配）**

```text
对每个观测通道 i：
  sigma_r,i^2 = 滑窗新息方差（分母 n-1）
  HPH_ii      = (H P- H^T)_ii
  R_est,i     = max(R_min,i, sigma_r,i^2 - HPH_ii)
  R_i,k       = clamp( (1-alpha_R) R_i,k-1 + alpha_R R_est,i, R_min,i, R_max,i )
```

- 被 NIS 门限拒绝的新息**不进入**统计窗口，避免异常值污染噪声估计。
- 原始传感器方差因子 `lambda = clamp(sigma_z^2 / sigma_ref^2, lambda_min, lambda_max)` 作为**可选辅助项**，第一版默认关闭。

**Q 自适应（主依据：加速度输入滑窗方差）**

```text
sigma_ax^2, sigma_ay^2 = 加速度滑窗方差
q_vi,k = clamp( (1-alpha_Q) q_vi,k-1 + alpha_Q * dt^2 * sigma_ai^2, q_vi,min, q_vi,max )
```

- 用窗口均值扣除后再算方差；真实加减速仍会抬高方差，因此设置上下限，并预留"仅静止时更新 Q"的开关。
- NIS 驱动的 Q 缩放 `gamma = clamp(NIS/dof, gamma_min, gamma_max)` 作为**可选模式**，默认关闭；避免 Q/R 同时跟随同一指标互相补偿（kalman.md 第 9.4 节明确警示）。
- 观测异常优先通过 R 与门限处理，不直接放大 Q。

**NIS 门限**

```text
NIS = r^T S^-1 r
编码器更新：dof = 3，默认门限 chi2(3, 0.99) ≈ 11.345
陀螺仪更新：dof = 1，默认门限 chi2(1, 0.99) ≈ 6.635
```

门限、dof 均由 position 层配置后传给 kalman 层；kalman 层只做纯数学判断。

### 2.9 更新拆分方式（推荐方案）

kalman.md 给出的是 4 维合并观测。本计划推荐拆成两次更新：

1. 编码器 3 维更新：`vx, vy, omega`
2. 陀螺仪 1 维更新：`gz = omega + bg`

理由：

- R 为对角阵时，两次独立观测的顺序更新与一次合并更新代数等价；
- 编码器和陀螺仪可以分别做 NIS 门限，一个传感器异常不会连带拒绝另一个；
- 允许将来两个传感器以不同频率到达；
- 每个更新维度更小，计算量更低。

> 若审阅时更希望严格按文档的 4 维合并更新，也可以改为单次 4 维更新，接口已经支持任意 NZ。

### 2.10 初始化

- 默认初始状态为零向量，初始协方差为配置的对角向量。
- 首帧有效编码器数据直接写入 `vx/vy/omega` 初值（`Config::seed_velocity_from_encoder`，默认开启）。否则滤波器从静止起动时，速度阶跃会被 NIS 门限反复拒绝，导致状态长期不更新。
- 提供可选的静止初始化校准器：采集 N 个 IMU 样本，静止时 `gz` 均值作为 `bg` 初值，方差作为 `R_g` 初值；不使用动态存储，只累计和与平方和。
- 航向与位置没有绝对观测，长期漂移属于方案固有边界，不在本库内"修复"。

---

## 3. 目录与文件规划

```text
position/
├── PLAN.md                       本文档（保留）
├── README.md                     实现完成后补充：用法、参数整定、限制
│
├── kalman/                       纯数学层（仅 Eigen + 标准库）
│   ├── kal_types.h               标量类型、固定尺寸矩阵别名
│   ├── kal_math.h                Clamp / WrapPi / Symmetrize / IsFinite / NIS
│   ├── kal_sliding_window.h      固定长度滑窗均值与无偏方差（无堆）
│   ├── kal_extended_filter.h     通用 EKF（模板化状态维数、模型、观测维数）
│   ├── kal_noise_adapter.h       新息协方差匹配的 R 自适应器
│   └── kal_nis.h                 NIS 门限与 gamma 计算（纯函数）
│
├── sensor/                       传感器包装层（仅标准库）
│   ├── sen_types.h               EncoderSample / ImuSample
│   ├── sen_source.h              通用 Source<Sample>：读函数指针 + 上下文
│   ├── sen_encoder.h             Encoder = Source<EncoderSample> 的具名包装
│   └── sen_imu.h                 Imu     = Source<ImuSample>     的具名包装
│
├── position/                     定位层（依赖 kalman/ 与 sensor/）
│   ├── pos_types.h               状态索引、ControlInput、Output、Health
│   ├── pos_config.h              Config、自适应参数、噪声上下限、默认值
│   ├── pos_motion_model.h        运动模型声明（Predict / Jacobian）
│   ├── pos_motion_model.cpp      七维状态方程与 F 的实现
│   ├── pos_calibrator.h          静止陀螺零偏校准器（可选初始化）
│   ├── pos_calibrator.cpp
│   ├── pos_locator.h             Locator：组合 EKF、传感器、自适应器
│   └── pos_locator.cpp           Step 流程、健康状态、参数校验
│
└── test/                         仅宿主机验证，使用 GoogleTest
    ├── CMakeLists.txt
    ├── run_tests.sh              构建 + 运行 + 日志落盘到 test/log/
    ├── log/                      测试输出日志（自动生成）
    ├── test_motion_model.cpp     预测与 F 的有限差分对比
    ├── test_sliding_window.cpp   滑窗均值/方差
    ├── test_ekf.cpp              静止、匀速、定角速度场景
    ├── test_adaptation.cpp       自适应 R/Q 与 NIS 门限
    └── test_no_alloc.cpp         关闭 Eigen 堆分配后跑长序列
```

`test/` 与根 `CMakeLists.txt` 只用于宿主机验证；若目标工程使用 Keil/IAR/厂商 CMake，可以只拷贝前三个目录。

---

## 4. kalman/ 层设计

### 4.1 类型与数学工具

```cpp
namespace kalman
{
using Scalar = float;  // 可在此统一切换为 double

template <int N>            using Vector      = Eigen::Matrix<Scalar, N, 1>;
template <int Rows, int Cols> using Matrix    = Eigen::Matrix<Scalar, Rows, Cols>;
template <int N>            using SquareMatrix = Eigen::Matrix<Scalar, N, N>;

Scalar Clamp(Scalar value, Scalar lower, Scalar upper);
Scalar WrapPi(Scalar angle);                       // 归一化到 [-pi, pi)
template <int N> void Symmetrize(SquareMatrix<N>* matrix);
template <int N> bool IsFinite(const Vector<N>& vector);
template <int N> Scalar ComputeNis(const Vector<N>& innovation,
                                   const SquareMatrix<N>& covariance);
}
```

约束：`kal_math.h` 不包含任何模型或传感器语义，`WrapPi` 只是通用角度工具。

### 4.2 滑窗统计

```cpp
template <int Dim, int Length>
class SlidingWindowVariance
{
public:
    void Reset();
    void Push(const Vector<Dim>& sample);
    bool IsFull() const;
    int Size() const;

    const Vector<Dim>& Mean() const;
    const Vector<Dim>& Variance() const;  // 无偏样本方差（n-1），n<2 时为零

private:
    std::array<std::array<Scalar, Dim>, Length> buffer_{};  // 纯标量存储
    std::array<Scalar, Dim> sum_{};
    std::array<Scalar, Dim> sum_square_{};
    int head_ = 0;
    int size_ = 0;
};
```

- 使用纯标量数组而非 `std::array<Eigen::Vector>`，避免固定尺寸 Eigen 类型的对齐要求。
- `Length` 为编译期常量，内存占用固定：`Dim * Length * sizeof(Scalar)`。
- 方差用 `(sum_square - sum^2/n) / (n-1)` 计算，并对极小负值钳零。

### 4.3 通用 EKF

```cpp
template <int NZ>
struct UpdateResult
{
    enum class Status
    {
        kAccepted,
        kRejected,        // NIS 超门限，状态与协方差均未修改
        kNumericalError,  // S 非正定/非有限，状态与协方差均未修改
    };

    Status status = Status::kNumericalError;
    Vector<NZ> innovation = Vector<NZ>::Zero();
    SquareMatrix<NZ> innovation_covariance = SquareMatrix<NZ>::Zero();       // S
    SquareMatrix<NZ> measurement_prediction_covariance =
        SquareMatrix<NZ>::Zero();                                            // H P- H^T
    Scalar nis = 0;
};

template <int NX, typename Model>
class ExtendedKalmanFilter
{
public:
    using StateVector = Vector<NX>;
    using StateCovariance = SquareMatrix<NX>;
    using Input = typename Model::Input;

    void Reset(const StateVector& state, const StateCovariance& covariance);

    // 使用 Model::Predict 与 Model::Jacobian；返回 false 表示出现非有限值
    bool Predict(const Input& input, Scalar dt, const StateCovariance& process_noise);

    // 线性观测更新；NIS 超限时拒绝更新，但通过返回值报告 r/S/NIS
    template <int NZ>
    UpdateResult<NZ> Update(const Vector<NZ>& measurement,
                            const Matrix<NZ, NX>& observation,
                            const SquareMatrix<NZ>& measurement_noise,
                            Scalar nis_gate);

    const StateVector& State() const;
    const StateCovariance& Covariance() const;

private:
    StateVector state_ = StateVector::Zero();
    StateCovariance covariance_ = StateCovariance::Identity();
};
```

实现要点：

- `Update` 内部：`r = z - H x`；`S = H P H^T + R`；用 `LDLT`/`LLT` 求解，避免显式求逆；`K = P H^T S^-1`。
- Joseph 形式更新协方差，更新后 `Symmetrize()`。
- `Predict` 每次重新调用 `Model::Jacobian()`，不缓存 F。
- 所有局部量均为固定尺寸，不产生堆分配；不使用 `MatrixXd`、`JacobiSVD` 等可能动态分配的类型。
- 数值异常（NaN/Inf、S 不正定）时返回错误状态并保持状态/协方差不变，由上层决定降级策略。
- `UpdateResult` 按值返回（尺寸很小），不保存任意 NZ 的成员，从而一个滤波器实例可以接受不同维数的观测。

### 4.4 R 自适应器

```cpp
template <int NZ, int Length>
class InnovationNoiseAdapter
{
public:
    void Reset(const SquareMatrix<NZ>& initial_noise,
               const Vector<NZ>& noise_min,
               const Vector<NZ>& noise_max,
               Scalar alpha);

    // innovation: 当前被接受的新息
    // measurement_prediction_covariance: H P- H^T
    void Observe(const Vector<NZ>& innovation,
                 const SquareMatrix<NZ>& measurement_prediction_covariance);

    const SquareMatrix<NZ>& Noise() const;

private:
    SlidingWindowVariance<NZ, Length> window_;
    SquareMatrix<NZ> noise_ = SquareMatrix<NZ>::Zero();
    Vector<NZ> noise_min_ = Vector<NZ>::Zero();
    Vector<NZ> noise_max_ = Vector<NZ>::Zero();
    Scalar alpha_ = 0;
};
```

- 仅更新对角元；非对角元保持零，与第一版对角 R 假设一致。
- `Observe` 内部：`target_i = window_.Variance()[i] - hph_ii`，下限 `noise_min_i`，再做指数平滑并钳位。
- 窗口未满时不更新（或按已有样本计算并由上层决定；计划取"窗口未满时只积累、不更新 R"）。

### 4.5 NIS 工具

```cpp
namespace kalman
{
struct NisGate
{
    Scalar threshold = 0;   // chi-square 门限
};

Scalar NisScale(Scalar nis, int dof, Scalar scale_min, Scalar scale_max);
}
```

`NisScale` 用于可选的 Q 缩放模式，返回 `clamp(nis / dof, scale_min, scale_max)`。

---

## 5. sensor/ 层设计

### 5.1 样本类型与单位

```cpp
namespace sensor
{
struct EncoderSample
{
    float vx = 0.0f;             // BODY 前后速度 (m/s)
    float vy = 0.0f;             // BODY 左右速度 (m/s)
    float omega = 0.0f;          // BODY 角速度 (rad/s)
    std::uint32_t timestamp_us = 0;
};

struct ImuSample
{
    float ax = 0.0f;             // BODY 前后加速度 (m/s^2)，已重力补偿
    float ay = 0.0f;             // BODY 左右加速度 (m/s^2)
    float gz = 0.0f;             // 绕 Z 角速度 (rad/s)，未去零偏
    std::uint32_t timestamp_us = 0;
};
}
```

时间戳第一版只用于调试和后续扩展；`Locator::Step(dt)` 使用显式传入的 `dt`，不依赖平台时钟。

### 5.2 读函数指针包装

```cpp
template <typename Sample>
class Source
{
public:
    using ReadFunction = bool (*)(void* context, Sample* sample);

    void Bind(ReadFunction read, void* context = nullptr);
    bool Read(Sample* sample) const;   // 未绑定或回调返回 false 时返回 false
    bool IsBound() const;

private:
    ReadFunction read_ = nullptr;
    void* context_ = nullptr;
};

class Encoder : public Source<EncoderSample>
{
public:
    using Source<EncoderSample>::Source;
};

class Imu : public Source<ImuSample>
{
public:
    using Source<ImuSample>::Source;
};
```

- 采用**函数指针 + `void*` 上下文**，兼容 C HAL、C++ 驱动和裸机全局对象；不使用 `std::function`（可能分配）。
- 回调内部负责：总线读取、单位换算、坐标系调整、重力补偿、安装外参/杆臂补偿；本库只接收已经换算好的 BODY 物理量。
- 回调返回 `false` 表示本拍无有效数据（总线故障、校验失败等），定位层跳过对应观测并记录健康状态。
- 默认未绑定：`Read()` 返回 `false`，定位层退化为无该传感器。
- 不提供任何"假数据/随机数"实现，避免误把模拟量当真实传感器。

### 5.3 使用方式示例（计划中的形态）

```cpp
bool ReadMyEncoder(void* context, sensor::EncoderSample* sample)
{
    auto* hardware = static_cast<MyEncoderHardware*>(context);
    // 读取、换算成 m/s、rad/s
    sample->vx = hardware->GetVx();
    sample->vy = hardware->GetVy();
    sample->omega = hardware->GetOmega();
    return true;
}

sensor::Encoder encoder;
encoder.Bind(&ReadMyEncoder, &g_encoder_hardware);
```

### 5.4 sensor/ 的边界

- 不包含任何驱动头文件、HAL 调用、CAN/UART/SPI 代码。
- 不做滤波、不做积分、不做标定。
- 不持有大缓冲；`Source` 只有两个指针。

---

## 6. position/ 层设计

### 6.1 状态索引、输入与输出

```cpp
namespace position
{
enum StateIndex : int
{
    kPx = 0,
    kPy,
    kTheta,
    kVx,
    kVy,
    kOmega,
    kGyroBias,
    kStateDim,
};

using StateVector = kalman::Vector<kStateDim>;

struct ControlInput
{
    kalman::Scalar ax = 0;
    kalman::Scalar ay = 0;
};

struct Output
{
    kalman::Scalar px = 0;
    kalman::Scalar py = 0;
    kalman::Scalar theta = 0;
    kalman::Scalar vx = 0;
    kalman::Scalar vy = 0;
    kalman::Scalar omega = 0;
    kalman::Scalar gyro_bias = 0;
    bool valid = false;
};

struct Health
{
    bool encoder_bound = false;
    bool imu_bound = false;
    bool finite = true;
    std::uint32_t encoder_read_fail = 0;
    std::uint32_t imu_read_fail = 0;
    std::uint32_t encoder_rejected = 0;
    std::uint32_t gyro_rejected = 0;
};
}
```

### 6.2 运动模型

```cpp
struct MotionModel
{
    using Input = ControlInput;

    static void Predict(const StateVector& state, const Input& input, kalman::Scalar dt,
                        StateVector* predicted);
    static void Jacobian(const StateVector& state, const Input& input, kalman::Scalar dt,
                         kalman::SquareMatrix<kStateDim>* jacobian);
};
```

实现放在 `pos_motion_model.cpp`；公式严格对应第 2.3 / 2.4 节。

### 6.3 配置

```cpp
struct NoiseBounds
{
    kalman::Scalar min = 0;  // 对角元下限
    kalman::Scalar max = 0;  // 对角元上限
};

struct AdaptiveConfig
{
    bool enable_r_adaptation = true;
    bool enable_q_adaptation = true;
    bool enable_nis_q_scaling = false;   // 默认关闭，避免 Q/R 互相补偿
    bool only_adapt_q_when_still = false;

    kalman::Scalar alpha_r = 0.02f;
    kalman::Scalar alpha_q = 0.01f;
    kalman::Scalar lambda_min = 0.5f;    // 可选原始方差因子，默认不使用
    kalman::Scalar lambda_max = 10.0f;
    kalman::Scalar gamma_min = 0.5f;
    kalman::Scalar gamma_max = 5.0f;

    NoiseBounds encoder_vx;
    NoiseBounds encoder_vy;
    NoiseBounds encoder_omega;
    NoiseBounds gyro;
    NoiseBounds q_vx;
    NoiseBounds q_vy;
};

struct Config
{
    kalman::Scalar period = 0.001f;                    // 标称周期 (s)

    StateVector initial_state = StateVector::Zero();
    StateVector initial_variance = StateVector::Zero(); // P0 对角元

    StateVector base_process_noise = StateVector::Zero(); // Qd 对角元
    kalman::Vector<3> encoder_noise = kalman::Vector<3>::Zero();  // R_e 对角元
    kalman::Scalar gyro_noise = 0;                                // R_g

    kalman::Scalar encoder_nis_gate = 11.345f;  // chi2(3, 0.99)
    kalman::Scalar gyro_nis_gate = 6.635f;      // chi2(1, 0.99)

    kalman::Scalar fallback_accel_noise_scale = 10.0f;  // IMU 失效时 Q 放大倍数
    AdaptiveConfig adaptive;
};
```

- 所有参数均为固定尺寸值类型，无堆分配。
- 默认噪声数值只是"可运行占位"，文件内注释明确标注**必须通过静止采样与运动实验整定**。
- `initial_variance`、`base_process_noise` 使用 7 维向量存储对角元，内部转成对角矩阵。
- 窗口长度 `Length` 为编译期常量，统一由 `Locator` 内部定义（默认 100），避免运行时容器。

### 6.4 可选的静止校准器

```cpp
class Calibrator
{
public:
    void Start(int sample_count);
    bool Push(const sensor::ImuSample& sample);  // 返回 true 表示完成
    bool IsDone() const;

    kalman::Scalar GyroBias() const;
    kalman::Scalar GyroVariance() const;
    kalman::Scalar AccelVarianceX() const;
    kalman::Scalar AccelVarianceY() const;
};
```

- 只用累计和/平方和，`std::array` 固定存储，不保存样本序列。
- 校准期间不运行 EKF；完成后由使用方把结果写入 `Config` 的初值，或调用 `Locator::ApplyInitialBias()`。
- 该模块是可选项，不参与常规 `Step` 流程。

### 6.5 定位器

```cpp
class Locator
{
public:
    static constexpr int kNoiseWindow = 100;

    explicit Locator(const sensor::Encoder* encoder = nullptr,
                     const sensor::Imu* imu = nullptr);

    void SetSources(const sensor::Encoder* encoder, const sensor::Imu* imu);
    void Init(const Config& config);
    void Reset();

    // dt 由调用方给出；使用配置周期时调用 Step()
    bool Step(kalman::Scalar dt);
    bool Step();

    const StateVector& GetState() const;
    Output GetOutput() const;
    const Health& GetHealth() const;
    const Config& GetConfig() const;

private:
    using Filter = kalman::ExtendedKalmanFilter<kStateDim, MotionModel>;

    void PredictStep(const sensor::ImuSample& imu, bool imu_valid, kalman::Scalar dt);
    void EncoderUpdateStep(const sensor::EncoderSample& encoder);
    void GyroUpdateStep(const sensor::ImuSample& imu);
    void UpdateAdaptiveNoise(bool still);

    const sensor::Encoder* encoder_ = nullptr;
    const sensor::Imu* imu_ = nullptr;

    Config config_{};
    Filter filter_{};
    Health health_{};

    kalman::Vector<3> encoder_noise_ = kalman::Vector<3>::Zero();
    kalman::Scalar gyro_noise_ = 0;
    kalman::Scalar q_vx_ = 0;
    kalman::Scalar q_vy_ = 0;

    kalman::InnovationNoiseAdapter<3, kNoiseWindow> encoder_noise_adapter_{};
    kalman::InnovationNoiseAdapter<1, kNoiseWindow> gyro_noise_adapter_{};
    kalman::SlidingWindowVariance<2, kNoiseWindow> accel_window_{};
};
```

`Locator` 不拥有传感器对象，只保存指向调用方静态对象的指针；不复制、不分配。

### 6.6 Step 时序

```text
Step(dt)
  │
  ├─ 1. 读取编码器（若已绑定）
  │      成功 → 得到 z_e；失败 → health.encoder_read_fail++，本拍跳过编码器更新
  │
  ├─ 2. 读取 IMU（若已绑定）
  │      成功 → 得到 ax, ay, gz；失败 → 视为 u = 0 并放大 Q（fallback）
  │
  ├─ 3. 组装 Q
  │      Q = Qa(dt, 当前加速度噪声估计) + diag(base Qd)
  │
  ├─ 4. Predict(u, dt, Q)
  │      非线性状态预测 + F P F^T + Q；theta 暂不归一化
  │
  ├─ 5. 编码器更新
  │      H_e = EncoderH()
  │      result = filter.Update<3>(z_e, H_e, R_e, encoder_nis_gate)
  │      kAccepted → encoder_noise_adapter_.Observe(r, H P- H^T)
  │      kRejected → health.encoder_rejected++
  │
  ├─ 6. 陀螺仪更新
  │      H_g = GyroH()
  │      result = filter.Update<1>(gz, H_g, R_g, gyro_nis_gate)
  │      kAccepted → gyro_noise_adapter_.Observe(r, H P- H^T)
  │      kRejected → health.gyro_rejected++
  │
  ├─ 7. theta = WrapPi(theta)
  │
  └─ 8. 更新自适应统计与输出
         加速度滑窗 Push(ax, ay)
         按 alpha_Q 更新 q_vx / q_vy
         写 Output，更新 Health.finite
```

- 预测每拍都必须执行，保证位置随速度传播；IMU 失效时用零加速度并放大 Q。
- 编码器更新是速度/角速度的主要约束；IMU 陀螺更新负责 ω 与零偏的互补估计。
- 顺序：先预测，再编码器更新，再陀螺更新；两次更新之间的 P 是已更新的 P，这是顺序更新的标准形式。
- 第 8 步的加速度滑窗在预测之后压入，用于下一拍的 Q；第一拍 Qa 用配置初值。

### 6.7 线程与重入

- 不做内部同步；同一 `Locator` 实例不允许并发调用。
- 所有状态是成员变量，无全局变量；多个实例互不影响（RAM 允许时）。

---

## 7. 参数默认值与整定说明

来自 kalman.md 的起点参数：

| 参数 | 默认值 | 说明 |
|---|---|---|
| `period` | 0.001 s | 1 kHz |
| 滑窗长度 | 100 | 100 ms |
| `alpha_r` | 0.02 | R 平滑 |
| `alpha_q` | 0.01 | Q 平滑 |
| `lambda_min/max` | 0.5 / 10 | 原始方差因子（默认关闭） |
| `gamma_min/max` | 0.5 / 5 | NIS 的 Q 缩放（默认关闭） |
| `encoder_nis_gate` | 11.345 | chi2(3, 0.99) |
| `gyro_nis_gate` | 6.635 | chi2(1, 0.99) |

噪声初值（`R_e`、`R_g`、`Qd`、`P0`）在实现文件中给出**可运行的占位值**，并显著标注：

> 这些数值不是传感器实测噪声，必须通过静止采样、匀速、加减速和原地旋转实验整定。整定方法写入 README。

整定建议（写入 README）：

1. 静止采集编码器与 IMU，计算各通道方差，作为 `R` 的起点。
2. 匀速直线运动观察 `vx/vy` 新息均值，检查安装方向与比例因子。
3. 原地旋转观察 `omega` 与 `gz`，确认零偏收敛方向。
4. 逐步增大 `alpha_r/alpha_q` 提升跟踪速度，但不得让 R/Q 抖动。
5. 检查 NIS 长期均值是否接近 dof；持续偏大先查模型/传感器，而非直接放大 Q。

---

## 8. 无动态分配与可移植性措施

| 措施 | 说明 |
|---|---|
| 固定尺寸 Eigen | 仅 `Matrix<Scalar, N, M>`，禁止 `MatrixXf` / `VectorXf` / `Map` 到动态尺寸 |
| 无 STL 容器 | 仅 `std::array`；不使用 `std::vector`、`std::string`、`std::function` |
| 无 `new/delete` | 库内不出现；对象由调用方静态创建或栈上创建 |
| 无异常/RTTI | 不使用 `throw`、`try/catch`、`dynamic_cast`、`typeid` |
| 无 I/O | 库内不包含 `iostream`、`cstdio`；日志由上层处理 |
| 无操作系统 | 不使用线程、时钟、原子、文件、网络 |
| 回调而非接口 | 传感器接入用函数指针，避免虚函数表和潜在的堆对象 |
| 数值保护 | 求解前检查有限性；失败时保持原状态并返回错误 |
| 验证 | `test_no_alloc` 中调用 `Eigen::internal::set_is_malloc_allowed(false)`，跑 10k 拍 Step |

额外说明：

- Eigen 固定尺寸表达式和 `LDLT` 求解不会堆分配；测试会显式验证。
- `std::sin` / `std::cos` 来自 `<cmath>`，嵌入式工具链可正常链接。
- 若工具链对 `float` 与 Eigen 向量化有对齐限制，可在 `kal_types.h` 统一加 `Eigen::DontAlign`；第一版保持默认，测试中检查。

---

## 9. 错误处理与健康状态

- `Predict` / `Update` 通过返回值报告数值错误；不抛异常。
- `Step` 返回 `false` 表示本拍出现非有限值或配置非法；状态保持上一个有效值。
- `Health` 暴露：
  - 传感器是否绑定；
  - 读失败计数；
  - NIS 拒绝计数；
  - 数值是否有限。
- 连续多次拒绝、读失败或非有限值时，由上层决定停车/降级；本库不自动切换模式，避免隐藏行为。
- 配置校验：检查 `dt > 0`、噪声上下限 `min <= max`、初始方差非负、NIS 门限为正；非法配置在 `Init` 时置错误状态并拒绝运行。

---

## 10. 构建与验证计划

### 10.1 宿主机测试

使用 CMake + GoogleTest 构建仅宿主机可用的测试目标：

- Eigen 以 include-only 方式引入（`find_package(Eigen3)` 或 `-I` 路径）。
- GoogleTest 通过 `find_package(GTest REQUIRED)` 引入。
- 编译选项：`-std=c++17 -Wall -Wextra -Werror -fno-exceptions -fno-rtti`。
- 测试放在根目录 `test/`，`test/run_tests.sh` 负责构建、运行 ctest，并用 `tee` 把完整输出写入 `test/log/`。
- 测试用简单的自写 LCG 生成噪声，避免引入大依赖。

### 10.2 测试用例

| 测试 | 内容 | 通过标准 |
|---|---|---|
| `test_motion_model` | 用中心差分验证 `Jacobian` 与 `Predict` 一致 | 相对误差 < 1e-4 |
| `test_sliding_window` | 已知序列的均值/无偏方差 | 与解析值一致 |
| `test_ekf_static` | 静止输入 + 固定陀螺零偏 | 速度收敛到 0，`bg` 收敛到注入值附近 |
| `test_ekf_constant_velocity` | 匀速直线 + 噪声 | 长时间位置误差有界，速度误差 < 5% |
| `test_ekf_constant_turn` | 定角速度圆弧 | θ 跟踪，无符号错误 |
| `test_adaptation` | 突增观测噪声 / 异常值 | R 在有界范围内上调；异常新息被门限拒绝 |
| `test_no_alloc` | 关闭 Eigen 堆分配后连续 Step | 无分配断言触发，无 NaN |
| `test_invalid_config` | 负 dt、min > max | `Init`/`Step` 返回错误且不崩溃 |

测试只验证数值与流程，不替代实车整定；真实噪声参数必须实测。

### 10.3 嵌入式集成检查

- 编译产物不含 `operator new` / `malloc` 引用（可用 `nm` 检查）。
- 栈占用与静态内存占用写入 README（滑窗 100 拍约 1.6 KB 量级）。
- 1 kHz 下每拍计算量：7 维预测 + 3 维更新 + 1 维更新，固定尺寸运算，适合 Cortex-M7 级别 MCU。

---

## 11. 实施顺序（审阅通过后执行）

1. **脚手架**：创建目录、文件头模板、命名空间、类型别名。
2. **kalman 核心**：`kal_types.h`、`kal_math.h`、`kal_sliding_window.h`、`kal_extended_filter.h`；配 `test_motion_model` / `test_sliding_window` / `test_ekf`。
3. **kalman 自适应**：`kal_noise_adapter.h`、`kal_nis.h`；配 `test_adaptation`。
4. **sensor 层**：`sen_types.h`、`sen_source.h`、`sen_encoder.h`、`sen_imu.h`；用宿主侧回调做单元测试。
5. **position 基础版**：`pos_types.h`、`pos_config.h`、`pos_motion_model.*`、`pos_locator.*`，先固定 Q/R 跑通静止/匀速/旋转场景。
6. **position 自适应版**：接入 R 自适应、Q 自适应、NIS 门限与健康状态。
7. **可选初始化校准**：`pos_calibrator.*`。
8. **验证与文档**：`test_no_alloc`、README（用法、参数整定、能力边界）、静态内存报告。

每个阶段完成后可独立编译与测试；若中途审阅意见改变设计，先更新本 PLAN.md 再改代码。

---

## 12. 待确认的设计选择

请在审阅时确认以下几项（括号内为建议）：

1. **标量类型**：`kalman::Scalar = float`（建议，STM32 友好）还是 `double`？
2. **观测更新拆分**：编码器 3 维 + 陀螺 1 维的顺序更新（建议），还是严格按文档合并为 4 维一次更新？
3. **状态维数**：第一版保持 7 维（建议），还是直接加加速度计零偏扩展为 9 维？
4. **命名前缀**：`kal_ / sen_ / pos_`（建议，目录已表达类别）还是沿用参考工程的 `alg_ / dvc_ / mod_`？
5. **可选交付**：是否需要 `test/` + 根 `CMakeLists.txt`（已确认：需要，使用 GoogleTest，日志写入 `test/log/`）？
6. **启动校准**：第一版是否包含静止陀螺零偏校准器（建议包含，代码量很小），还是只提供配置初值？
7. **采样方式**：`Step(dt)` 显式传周期（建议），还是由样本时间戳自动计算 `dt`？
8. **单位确认**：位置 m、角度 rad、速度 m/s、角速度 rad/s、加速度 m/s²（建议），是否有不同的工程约定？

---

## 13. 已知风险与对策

| 风险 | 影响 | 对策 |
|---|---|---|
| 加速度计振动大 | Q 被错误放大、速度漂移 | 加速度方差钳位；可选"仅静止时更新 Q"；必要时关闭 Q 自适应 |
| 编码器打滑 | 速度观测错误 | NIS 门限拒绝异常新息；R 自适应；上层可临时解除编码器绑定 |
| 无绝对航向 | θ 长期漂移 | 文档明确能力边界；后续可加外部航向观测（接口已支持任意观测） |
| 无绝对位置 | 位置长期漂移 | 同上；本库不承诺长期绝对精度 |
| 两个传感器时间不同步 | 快速旋转时位置误差 | 建议同一周期采样；接口保留时间戳，后续可做延迟对齐 |
| Q/R 互相补偿 | 噪声模型失去物理意义 | 默认只做 R 自适应 + 加速度驱动的 Q；NIS 缩放 Q 默认关闭 |
| 数值发散 | 协方差失去正定 | Joseph 形式 + 对称化 + 有限性检查 + 更新拒绝 |
| 对齐问题（Eigen 固定向量） | 严格平台上报错 | 滑窗用标量数组；必要时统一 `DontAlign` |

---

## 14. 审阅结论记录

> 审阅意见与最终决策在此追加，便于后续追溯。

- 以上通过
- 新增要求，写好后在根目录写个test/测试，用googletest框架，系统已经安装好了，并把测试输出日至保存在test/log
- 卡尔曼库用 `namespace kalman` 包裹
- 传感器库用 `namespace sensor` 包裹
- 定位库用 `namespace position` 包裹

### 实现结果（2026-10-30）

- 目录与命名按本计划落地，命名空间已改为小写 `kalman` / `sensor` / `position`。
- 测试位于根目录 `test/`，使用 GoogleTest；`test/run_tests.sh` 构建并运行，
  每项测试日志写入 `test/log/<name>.log`，ctest 汇总日志写入 `test/log/ctest_<时间戳>.log`，
  `test/log/latest.log` 指向最近一次汇总日志。
- 测试结果：5 个测试可执行文件全部通过（滑窗、运动模型/F 有限差分、EKF 静止/匀速/定角速度/异常/配置、
  自适应 R/Q/NIS/校准、关闭 Eigen 堆分配后 10000 拍）。
- 实现补充：首帧编码器速度播种（见 2.10）；K 增益按列求解，避免 Eigen 矩阵右端项的块求解堆路径，
  `nm` 检查 `robot_location_core` 已无 `malloc/free/operator new` 未定义引用。
- `sizeof(position::Locator)` 约 3.1 KB（含 3 个长度 100 的滑窗），见 README。
