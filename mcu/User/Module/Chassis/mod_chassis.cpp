/**
 * @file    mod_chassis.cpp
 * @author  lyh
 * @date    2026-11-28
 * @brief   差速底盘实现
 */
#include "mod_chassis.h"

#include "alg_math.h"

// 调试模式 J-Link/串口可读写的符号:
//   可写: chassis_dbg_enable           1=PID 运行, 0=停止并复位积分(滑行)
//         chassis_dbg_target_left/right 电机轴目标角速度 rad/s(编码器递增为正)
//         chassis_dbg_kp/ki/kd          PID 参数
//         chassis_dbg_dead_zone         误差死区 rad/s
//         chassis_dbg_out_max/i_out_max PID 输出限幅 / 积分限幅(±32767 = 满占空比)
//   只读: chassis_dbg_now_left/right     实测角速度 rad/s(编码器递增为正)
//         chassis_dbg_out_left/right     PID 输出占空比(-1 ~ 1)
extern "C"
{
volatile uint8_t chassis_dbg_enable = 0u;
volatile float chassis_dbg_target_left = 0.0f;
volatile float chassis_dbg_target_right = 0.0f;
volatile float chassis_dbg_kp = 0.0f;
volatile float chassis_dbg_ki = 0.0f;
volatile float chassis_dbg_kd = 0.0f;
volatile float chassis_dbg_dead_zone = 0.0f;
volatile float chassis_dbg_out_max = 32767.0f;
volatile float chassis_dbg_i_out_max = 13106.8f;

volatile float chassis_dbg_now_left = 0.0f;
volatile float chassis_dbg_now_right = 0.0f;
volatile float chassis_dbg_out_left = 0.0f;
volatile float chassis_dbg_out_right = 0.0f;
}

namespace
{

// 编码器速度滤波配置:
//   默认中值 3 点, 剔除单次漏计/毛刺;
//   如需 EMA: {SpeedFilter::Strategy::kEma, SpeedFilter::EmaConfig{0.3f}, {}}
constexpr mod::SpeedFilter::Config kEncoderSpeedFilterConfig{
    mod::SpeedFilter::Strategy::kMedian,
    mod::SpeedFilter::EmaConfig{0.3f},
    mod::SpeedFilter::MedianConfig{3},
};

} // namespace

namespace mod
{

Chassis::Chassis(dev::MotorBase &motor_left_speed, dev::MotorBase &motor_right_speed,
                 dev::QuadratureDecoder &encoder_left,
                 dev::QuadratureDecoder &encoder_right,
                 const Mechanical &mechanical)
    : Chassis(motor_left_speed, motor_right_speed, encoder_left, encoder_right,
              mechanical, Limit{})
{
}

Chassis::Chassis(dev::MotorBase &motor_left_speed, dev::MotorBase &motor_right_speed,
                 dev::QuadratureDecoder &encoder_left,
                 dev::QuadratureDecoder &encoder_right,
                 const Mechanical &mechanical,
                 const Limit &limit)
    : motor_left_speed_(motor_left_speed), motor_right_speed_(motor_right_speed),
      encoder_left_(encoder_left), encoder_right_(encoder_right),
      mechanical_(mechanical), limit_(limit)
{
}

void Chassis::Init(const alg::PidParameters &pid_param, Mode mode)
{
    mode_ = mode;

    // 编码器按电机轴每转计数配置: 线数 * 4
    encoder_left_.SetCountsPerRev(mechanical_.encoder_lines * 4.0f);
    encoder_right_.SetCountsPerRev(mechanical_.encoder_lines * 4.0f);
    encoder_left_filter_.Init(kEncoderSpeedFilterConfig);
    encoder_right_filter_.Init(kEncoderSpeedFilterConfig);

    // MotorSpeedController::Init() 内部会初始化对应电机
    motor_left_speed_.Init(pid_param);
    motor_right_speed_.Init(pid_param);

    if (mode_ == Mode::kDebug)
    {
        // 调试初值取 Init 传入的 PID 参数, 目标速度清零, 默认不使能输出
        chassis_dbg_enable = 0u;
        debug_running_ = false;
        chassis_dbg_target_left = 0.0f;
        chassis_dbg_target_right = 0.0f;
        chassis_dbg_kp = pid_param.k_p;
        chassis_dbg_ki = pid_param.k_i;
        chassis_dbg_kd = pid_param.k_d;
        chassis_dbg_dead_zone = pid_param.dead_zone;
        chassis_dbg_out_max = pid_param.out_max;
        chassis_dbg_i_out_max = pid_param.i_out_max;
        chassis_dbg_now_left = 0.0f;
        chassis_dbg_now_right = 0.0f;
        chassis_dbg_out_left = 0.0f;
        chassis_dbg_out_right = 0.0f;
    }
}

void Chassis::SetTarget(float linear, float angular)
{
    // 调试模式不接受遥控/上层目标
    if (mode_ == Mode::kDebug)
    {
        return;
    }

    const float max_linear =
        (limit_.max_linear_velocity > 0.0f) ? limit_.max_linear_velocity : 0.0f;
    const float max_angular =
        (limit_.max_angular_velocity > 0.0f) ? limit_.max_angular_velocity : 0.0f;

    // 归一化指令 -1 ~ +1 -> 最大速度, 并限幅
    alg::MathClamp(linear, -1.0f, 1.0f);
    alg::MathClamp(angular, -1.0f, 1.0f);

    target_velocity_.linear = linear * max_linear;
    target_velocity_.angular = angular * max_angular;
}

void Chassis::SetTargetLinear(float linear)
{
    if (mode_ == Mode::kDebug)
    {
        return;
    }

    const float max_linear =
        (limit_.max_linear_velocity > 0.0f) ? limit_.max_linear_velocity : 0.0f;

    alg::MathClamp(linear, -1.0f, 1.0f);
    target_velocity_.linear = linear * max_linear;
}

void Chassis::SetTargetAngular(float angular)
{
    if (mode_ == Mode::kDebug)
    {
        return;
    }

    const float max_angular =
        (limit_.max_angular_velocity > 0.0f) ? limit_.max_angular_velocity : 0.0f;

    alg::MathClamp(angular, -1.0f, 1.0f);
    target_velocity_.angular = angular * max_angular;
}

const ChassisVelocity &Chassis::GetTargetVelocity() const
{
    return target_velocity_;
}

const ChassisVelocity &Chassis::GetNowVelocity() const
{
    return now_velocity_;
}

void Chassis::TimerUpdateCallback(float dt_s)
{
    // 更新编码器速度, GetSpeedRad() 为电机轴角速度, rad/s
    encoder_left_.TimerUpdateCallback(dt_s);
    encoder_right_.TimerUpdateCallback(dt_s);

    // 编码器速度先经滤波(默认中值), 抑制单次漏计/量化造成的尖峰
    const float motor_left_speed =
        encoder_left_filter_.Update(encoder_left_.GetSpeedRad());
    const float motor_right_speed =
        encoder_right_filter_.Update(encoder_right_.GetSpeedRad());

    // 先统一到"底盘前进为正"的轮角速度, 再走差速运动学
    const float left_wheel =
        motor_left_speed * mechanical_.left_direction / mechanical_.gear_ratio;
    const float right_wheel =
        motor_right_speed * mechanical_.right_direction / mechanical_.gear_ratio;

    const float half_track = mechanical_.wheel_track * 0.5f;

    // 供遥测上报的左右轮线速度, m/s
    left_wheel_velocity_ = left_wheel * mechanical_.wheel_radius;
    right_wheel_velocity_ = right_wheel * mechanical_.wheel_radius;

    // 正运动学: 左右轮角速度 -> 当前线速度 / 角速度
    now_velocity_.linear =
        (left_wheel + right_wheel) * mechanical_.wheel_radius * 0.5f;
    now_velocity_.angular =
        (right_wheel - left_wheel) * mechanical_.wheel_radius / mechanical_.wheel_track;

    if (mode_ == Mode::kDebug)
    {
        UpdateDebug(dt_s, motor_left_speed, motor_right_speed);
        return;
    }

    // 逆运动学: 目标线速度 / 角速度 -> 左右轮线速度 -> 左右轮角速度
    const float left_linear =
        target_velocity_.linear - target_velocity_.angular * half_track;
    const float right_linear =
        target_velocity_.linear + target_velocity_.angular * half_track;

    const float left_wheel_target = left_linear / mechanical_.wheel_radius;
    const float right_wheel_target = right_linear / mechanical_.wheel_radius;

    // 轮角速度 -> 电机轴目标角速度, 再交给单电机速度环
    // 反馈直接用编码器原始符号(duty>0 时计数递增), 目标按方向系数换算;
    // 两者同时乘方向系数会在 right_direction=-1 时变成正反馈导致飞车
    motor_left_speed_.SetNowSpeed(motor_left_speed);
    motor_left_speed_.SetTargetSpeed(left_wheel_target * mechanical_.gear_ratio *
                                     mechanical_.left_direction);
    motor_left_speed_.TimerUpdateCallback(dt_s);

    motor_right_speed_.SetNowSpeed(motor_right_speed);
    motor_right_speed_.SetTargetSpeed(right_wheel_target * mechanical_.gear_ratio *
                                      mechanical_.right_direction);
    motor_right_speed_.TimerUpdateCallback(dt_s);

    UpdateStall(dt_s);
}

/**
 * @brief 调试模式控制周期: PID 参数与目标速度全部来自 chassis_dbg_* 变量
 * @param dt_s 控制周期, s
 * @param motor_left_speed 左编码器实测电机轴角速度, rad/s
 * @param motor_right_speed 右编码器实测电机轴角速度, rad/s
 */
void Chassis::UpdateDebug(float dt_s, float motor_left_speed, float motor_right_speed)
{
    // 调试模式直接使用编码器原始符号(duty>0 时计数递增), 不受机械方向系数影响
    const float left = motor_left_speed;
    const float right = motor_right_speed;

    if (chassis_dbg_enable == 0u)
    {
        // 关闭时复位一次积分, 之后参数全 0 使 PID 输出恒 0, 电机滑行
        if (debug_running_)
        {
            motor_left_speed_.Reset();
            motor_right_speed_.Reset();
            debug_running_ = false;
        }

        alg::PidParameters zero{};
        zero.d_t = dt_s;
        motor_left_speed_.SetPidParameters(zero);
        motor_right_speed_.SetPidParameters(zero);
        motor_left_speed_.SetNowSpeed(left);
        motor_right_speed_.SetNowSpeed(right);
        motor_left_speed_.SetTargetSpeed(0.0f);
        motor_right_speed_.SetTargetSpeed(0.0f);
        motor_left_speed_.TimerUpdateCallback(dt_s);
        motor_right_speed_.TimerUpdateCallback(dt_s);
    }
    else
    {
        debug_running_ = true;

        // 每周期从 J-Link/串口可写变量刷新 PID 参数, 不重置积分
        alg::PidParameters param{};
        param.k_p = chassis_dbg_kp;
        param.k_i = chassis_dbg_ki;
        param.k_d = chassis_dbg_kd;
        param.dead_zone = chassis_dbg_dead_zone;
        param.out_max = chassis_dbg_out_max;
        param.i_out_max = chassis_dbg_i_out_max;
        param.d_t = dt_s;
        param.d_first = true;

        motor_left_speed_.SetPidParameters(param);
        motor_right_speed_.SetPidParameters(param);

        motor_left_speed_.SetNowSpeed(left);
        motor_right_speed_.SetNowSpeed(right);
        motor_left_speed_.SetTargetSpeed(chassis_dbg_target_left);
        motor_right_speed_.SetTargetSpeed(chassis_dbg_target_right);
        motor_left_speed_.TimerUpdateCallback(dt_s);
        motor_right_speed_.TimerUpdateCallback(dt_s);
    }

    chassis_dbg_now_left = motor_left_speed_.GetNowSpeed();
    chassis_dbg_now_right = motor_right_speed_.GetNowSpeed();
    chassis_dbg_out_left = motor_left_speed_.GetOutput();
    chassis_dbg_out_right = motor_right_speed_.GetOutput();

    UpdateStall(dt_s);
}


void Chassis::SetStallConfig(const StallConfig &config)
{
    stall_config_ = config;
}

void Chassis::UpdateStall(float dt_s)
{
    if (dt_s <= 0.0f)
    {
        return;
    }

    const float left_duty = motor_left_speed_.GetOutput();
    const float right_duty = motor_right_speed_.GetOutput();
    const float left_speed = motor_left_speed_.GetNowSpeed();
    const float right_speed = motor_right_speed_.GetNowSpeed();

    const bool left_cond =
        (left_duty >= stall_config_.duty_threshold ||
         left_duty <= -stall_config_.duty_threshold) &&
        (left_speed <= stall_config_.speed_threshold &&
         left_speed >= -stall_config_.speed_threshold);
    const bool right_cond =
        (right_duty >= stall_config_.duty_threshold ||
         right_duty <= -stall_config_.duty_threshold) &&
        (right_speed <= stall_config_.speed_threshold &&
         right_speed >= -stall_config_.speed_threshold);

    if (left_cond)
    {
        left_stall_s_ += dt_s;
        if (left_stall_s_ * 1000.0f >= static_cast<float>(stall_config_.duration_ms))
        {
            left_stalled_ = true;
        }
    }
    else
    {
        left_stall_s_ = 0.0f;
        left_stalled_ = false;
    }

    if (right_cond)
    {
        right_stall_s_ += dt_s;
        if (right_stall_s_ * 1000.0f >= static_cast<float>(stall_config_.duration_ms))
        {
            right_stalled_ = true;
        }
    }
    else
    {
        right_stall_s_ = 0.0f;
        right_stalled_ = false;
    }
}

} // namespace mod
