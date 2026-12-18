# Chassis 模块（差速底盘）

`mod::Chassis` 负责差速小车的 **任务空间速度（线速度/角速度）↔ 左右轮电机速度** 换算，
以及左右两路单电机速度闭环。模块不直接访问硬件寄存器，只依赖 `dev::MotorBase` 与
`dev::QuadratureDecoder` 抽象，由上层（BSP / Robot）注入具体对象。

## 文件

| 文件 | 说明 |
|---|---|
| `mod_chassis.h` | 对外接口：`Chassis`、`ChassisVelocity`、`Mechanical`、`Limit`、`Mode` |
| `mod_chassis.cpp` | 运动学换算、速度环调度、调试模式与 `chassis_dbg_*` 变量 |
| `mod_speed_filter.h/.cpp` | 速度滤波类：策略可选（直通 / EMA / 中值），含配置结构体 |
| `pid-tuning.md` | PID 调参方法、调试命令行、实测参数与验收标准 |

## 术语与单位

| 量 | 单位 / 约定 |
|---|---|
| 线速度 linear | m/s，前进为正 |
| 角速度 angular | rad/s，**逆时针（左转）为正** |
| 轮半径 / 轮距 / 减速比 | m / m / 无量纲（`Mechanical`） |
| 编码器计数 | `encoder_lines × 4` counts / 电机轴 rev（当前 13 线 → 52 counts/rev） |
| 速度环速度 | **电机轴 rad/s**（编码器计数递增为正） |
| 速度环输出 | PID 量纲 `±16384`，由 `MotorSpeedController` 换算为占空比 `±1.0`（满占空比 = 16384） |
| 控制周期 | 由上层调用 `TimerUpdateCallback(dt_s)` 决定，当前 10 ms |

> 10 ms 周期、52 counts/rev 下，1 个编码器计数的速度分辨率约 12.1 rad/s，低速时会有明显的量化台阶。

## 接口

### 数据结构

```cpp
// 底盘速度: 线速度 m/s, 角速度 rad/s, 逆时针为正
struct ChassisVelocity
{
    float linear = 0.0f;
    float angular = 0.0f;
};

// 机械参数(当前为占位值, 装配后按实物修改)
struct Mechanical
{
    float wheel_radius = 0.0325f;   // 轮半径, m
    float wheel_track = 0.15f;      // 两轮中心距, m
    float gear_ratio = 30.0f;       // 电机到轮的减速比
    float encoder_lines = 13.0f;    // 编码器每转线数, 四倍频后 lines * 4
    int8_t left_direction = 1;      // 左轮正方向系数, +1 或 -1
    int8_t right_direction = -1;    // 右轮正方向系数, +1 或 -1
};

// 最大速度(Limit): 归一化指令 ±1 对应的车体速度
struct Limit
{
    float max_linear_velocity = 0.6f;   // m/s
    float max_angular_velocity = 1.0f;  // rad/s
};

// 工作模式
enum class Mode
{
    kNormal = 0,   // 接受 SetTarget 的目标速度
    kDebug,        // 忽略 SetTarget, 由串口/J-Link 直接调 PID
};
```

### 构造与初始化

```cpp
Chassis(dev::MotorBase &motor_left_speed, dev::MotorBase &motor_right_speed,
        dev::QuadratureDecoder &encoder_left,
        dev::QuadratureDecoder &encoder_right,
        const Mechanical &mechanical);

Chassis(dev::MotorBase &motor_left_speed, dev::MotorBase &motor_right_speed,
        dev::QuadratureDecoder &encoder_left,
        dev::QuadratureDecoder &encoder_right,
        const Mechanical &mechanical,
        const Limit &limit);

// pid_param: 左右速度环共用; mode 默认 kNormal
void Init(const alg::PidParameters &pid_param, Mode mode = Mode::kNormal);
```

- `Init()` 会配置编码器每转计数（`encoder_lines * 4`）并初始化左右 `MotorSpeedController`；
- `MotorSpeedController::Init()` 内部会调用对应电机的 `Init()`；
- 不传 `limit` 的构造函数使用 `Limit` 默认值。

### 运行时接口

```cpp
// 归一化目标指令: linear/angular 范围 -1 ~ +1
// 内部按 Limit 映射到最大速度(0 -> 0, ±1 -> ±max, 符号保留方向)
void SetTarget(float linear, float angular);
void SetTargetLinear(float linear);
void SetTargetAngular(float angular);

const ChassisVelocity &GetTargetVelocity() const;
const ChassisVelocity &GetNowVelocity() const;

// 每个控制周期调用一次, dt_s 单位秒
void TimerUpdateCallback(float dt_s);
```

- `kDebug` 模式下 `SetTarget*()` 为空操作（不接受遥控/上层指令）。
- `GetNowVelocity()` 为最近一次 `TimerUpdateCallback()` 由编码器算出的正运动学结果，单位 m/s、rad/s。

## 控制流程（`TimerUpdateCallback`）

```
1. 左右编码器 TimerUpdateCallback(dt_s) 计算电机轴角速度, 经 `SpeedFilter` 滤波得到 motor_left_speed / motor_right_speed
   (默认 3 点中值滤波, 配置在 `mod_chassis.cpp` 的 `kEncoderSpeedFilterConfig`)
2. 正运动学:
       left_wheel  = motor_left_speed  * left_direction  / gear_ratio
       right_wheel = motor_right_speed * right_direction / gear_ratio
       now.linear  = (left_wheel + right_wheel) * wheel_radius / 2
       now.angular = (right_wheel - left_wheel) * wheel_radius / wheel_track
3. kDebug 模式 -> UpdateDebug(): 用 chassis_dbg_* 变量直接驱动左右速度环, 然后返回
4. 逆运动学:
       left_linear  = target.linear - target.angular * wheel_track / 2
       right_linear = target.linear + target.angular * wheel_track / 2
       left_wheel_target  = left_linear  / wheel_radius
       right_wheel_target = right_linear / wheel_radius
5. 轮角速度 -> 电机轴目标角速度(乘 gear_ratio 和方向系数), 交给左右 MotorSpeedController
6. 速度环 PID 输出(±16384) -> 除以 kPidOutputFullScale 得占空比 -> 电机 SetDuty -> 写入硬件
```

> 左右方向系数 `left/right_direction` 用于让两侧电机的“正转”都对应车体前进；
> 当前 `right_direction = -1` 为占位值，正式使用前需按实际安装方向确认。

## 两种模式

### kNormal（默认）

- 由上层（`Robot`）每 10 ms 根据 CRSF 遥控右摇杆 Y/X 调用 `SetTarget()`：
  - `right_y(-1~+1) → linear(-1~+1)`，`right_x(-1~+1) → angular(-1~+1)`
  - 底盘内部按 `Limit` 映射为最大线速度/角速度（当前 0.6 m/s、1.0 rad/s）
- 失联时上层调用 `SetTarget(0, 0)`。
- 速度环参数来自 `Robot::Init()` 中的 `alg::PidParameters`。

### kDebug（调 PID 用）

- 忽略 `SetTarget*()`，`chassis_dbg_*` 全局变量（`extern "C"`）是唯一输入/输出：

| 符号 | 读写 | 含义 |
|---|---|---|
| `chassis_dbg_enable` | R/W | `1`=PID 运行；`0`=停止并复位积分（滑行） |
| `chassis_dbg_target_left/right` | R/W | 电机轴目标角速度 rad/s（编码器递增为正） |
| `chassis_dbg_kp/ki/kd` | R/W | PID 参数 |
| `chassis_dbg_dead_zone` | R/W | 误差死区 rad/s |
| `chassis_dbg_out_max/i_out_max` | R/W | PID 输出限幅 / 积分限幅（±16384 = 满占空比） |
| `chassis_dbg_now_left/right` | R | 实测电机轴角速度 rad/s |
| `chassis_dbg_out_left/right` | R | PID 输出换算后的占空比 -1~1 |

- 调试模式默认 `chassis_dbg_enable = 0`（输出 0、电机滑行）。
- 调试回授直接使用编码器原始符号（不乘 `Mechanical` 方向系数），避免占位方向参数造成正反馈。
- 可通过 **UART3 串口命令行（115200）** 或 **J-Link/SWD 直接写符号** 操作；
  命令格式、脚本示例、调参步骤与实测结果见 [`pid-tuning.md`](pid-tuning.md)。

## 上层接入示例（`Robot`）

```cpp
// 构造: 注入 BSP 的电机与编码器
Robot::Robot(drv::Led &status_led)
    : mechanical_(),
      chassis_(motor_a, motor_b, encoder_e1, encoder_e2, mechanical_)
{
}

// 初始化: 传入 PID 参数与模式
alg::PidParameters pid{};
pid.k_p = 16.384f;     // 等价 0.001 * 16384
pid.k_i = 65.536f;    // 等价 0.004 * 16384
pid.k_d = 0.0f;
pid.out_max = 16384.0f;      // 满占空比 1.0
pid.i_out_max = 6553.6f;    // 等价 0.4 * 16384
pid.d_first = true;
chassis_.Init(pid, kChassisMode);   // kChassisMode: kNormal / kDebug

// 10 ms 控制回调
if (online)
{
    chassis_.SetTarget(right_y, right_x);   // 右Y线速度, 右X角速度(归一化 -1~+1)
}
else
{
    chassis_.SetTarget(0.0f, 0.0f);
}
chassis_.TimerUpdateCallback(dt_s);
```

## 当前参数（2026-12-19 实测）

- PID（写在 `Robot::Init()`）：`Kp=16.384`、`Ki=65.536`、`Kd=0`、`out_max=16384`、`i_out_max=6553.6`、`dead_zone=0`、`d_first=true`（输出量纲 ±16384 = 满占空比 ±1.0，等价旧值 `0.001/0.004/1.0/0.4`）
- 实测结果与验收标准：见 [`pid-tuning.md`](pid-tuning.md)
- `Mechanical` 仍为占位值（轮半径/轮距/减速比/右轮方向），需按实车测量后更新
- `Limit` 最大速度当前为 `0.6 m/s`、`1.0 rad/s`（归一化 ±1 对应值）
- 当前 `out_max=16384`（满占空比），满占空比空载实测约 1000 rad/s 电机轴（约 1.09 m/s）；`Limit` 最大 0.6 m/s 对应约 554 rad/s，留有裕量

## 编码器速度滤波

`mod::SpeedFilter` 位于 `mod_speed_filter.h/.cpp`，策略与参数通过 `SpeedFilter::Config` 直接配置：

```cpp
// 默认: 3 点中值滤波(剔除孤立毛刺)
constexpr mod::SpeedFilter::Config kEncoderSpeedFilterConfig{
    mod::SpeedFilter::Strategy::kMedian,
    mod::SpeedFilter::EmaConfig{0.3f},
    mod::SpeedFilter::MedianConfig{3},
};

// 切换 EMA:
// {SpeedFilter::Strategy::kEma, SpeedFilter::EmaConfig{0.3f}, {}}

// 切换直通:
// {SpeedFilter::Strategy::kNone, {}, {}}
```

- `EmaConfig::alpha`：0~1，越小越平滑但相位滞后越大
- `MedianConfig::order`：奇数窗口点数，1~7，越大抗连续毛刺越强但延迟越大
- 在 `Chassis::Init()` 中用 `kEncoderSpeedFilterConfig` 初始化左右两个滤波器；
  滤波结果同时用于 `now_velocity_` 与速度环反馈

## 已知限制与注意事项

1. 机械参数与右侧方向系数为占位值，未实测前不要直接用于实际车体运动学。
2. 速度环反馈分辨率受 52 counts/rev + 10 ms 周期限制（≈12.1 rad/s/计数），低速存在量化极限环，
   评估稳态误差时需考虑。
3. `kDebug` 下 `SetTarget()` 无效；正常模式/调试模式切换由 `Init()` 的 `mode` 决定，
   需要在 `ita_robot.cpp` 中修改 `kChassisMode` 并重新编译烧录。
4. `Chassis` 不负责电机 PWM 硬件写入，由 `MotorSpeedController` 调用 `MotorBase` 完成；
   具体驱动芯片（AT8236）行为见 `User/Device/dev_motor.*`。
5. 本模块不包含循迹、IMU 姿态闭环等功能。
