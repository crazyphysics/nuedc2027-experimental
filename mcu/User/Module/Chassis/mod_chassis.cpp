/**
 * @file    mod_chassis.cpp
 * @author  lyh
 * @date    2026-11-28
 * @brief   差速底盘实现
 */
#include "mod_chassis.h"

#include "alg_math.h"

namespace mod
{

Chassis::Chassis(dev::MotorBase &left_motor, dev::MotorBase &right_motor,
                 dev::QuadratureDecoder &left_encoder,
                 dev::QuadratureDecoder &right_encoder,
                 const Mechanical &mechanical)
    : Chassis(left_motor, right_motor, left_encoder, right_encoder,
              mechanical, Limit{})
{
}

Chassis::Chassis(dev::MotorBase &left_motor, dev::MotorBase &right_motor,
                 dev::QuadratureDecoder &left_encoder,
                 dev::QuadratureDecoder &right_encoder,
                 const Mechanical &mechanical,
                 const Limit &limit)
    : left_speed_(left_motor), right_speed_(right_motor),
      left_encoder_(left_encoder), right_encoder_(right_encoder),
      mechanical_(mechanical), limit_(limit)
{
}

void Chassis::Init(const alg::PidParameters &pid_param)
{
    // 编码器按电机轴每转计数配置: 线数 * 4
    left_encoder_.SetCountsPerRev(mechanical_.encoder_lines * 4.0f);
    right_encoder_.SetCountsPerRev(mechanical_.encoder_lines * 4.0f);

    // MotorSpeedController::Init() 内部会初始化对应电机
    left_speed_.Init(pid_param);
    right_speed_.Init(pid_param);
}

void Chassis::SetTarget(float linear, float angular)
{
    const float max_linear =
        (limit_.max_linear_velocity > 0.0f) ? limit_.max_linear_velocity : 0.0f;
    const float max_angular =
        (limit_.max_angular_velocity > 0.0f) ? limit_.max_angular_velocity : 0.0f;

    target_velocity_.linear = linear;
    target_velocity_.angular = angular;
    alg::MathClamp(target_velocity_.linear, -max_linear, max_linear);
    alg::MathClamp(target_velocity_.angular, -max_angular, max_angular);
}

void Chassis::SetTargetLinear(float linear)
{
    const float max_linear =
        (limit_.max_linear_velocity > 0.0f) ? limit_.max_linear_velocity : 0.0f;

    target_velocity_.linear = linear;
    alg::MathClamp(target_velocity_.linear, -max_linear, max_linear);
}

void Chassis::SetTargetAngular(float angular)
{
    const float max_angular =
        (limit_.max_angular_velocity > 0.0f) ? limit_.max_angular_velocity : 0.0f;

    target_velocity_.angular = angular;
    alg::MathClamp(target_velocity_.angular, -max_angular, max_angular);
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
    left_encoder_.TimerUpdateCallback(dt_s);
    right_encoder_.TimerUpdateCallback(dt_s);

    const float left_motor = left_encoder_.GetSpeedRad();
    const float right_motor = right_encoder_.GetSpeedRad();

    // 先统一到"底盘前进为正"的轮角速度, 再走差速运动学
    const float left_wheel =
        left_motor * mechanical_.left_direction / mechanical_.gear_ratio;
    const float right_wheel =
        right_motor * mechanical_.right_direction / mechanical_.gear_ratio;

    const float half_track = mechanical_.wheel_track * 0.5f;

    // 正运动学: 左右轮角速度 -> 当前线速度 / 角速度
    now_velocity_.linear =
        (left_wheel + right_wheel) * mechanical_.wheel_radius * 0.5f;
    now_velocity_.angular =
        (right_wheel - left_wheel) * mechanical_.wheel_radius / mechanical_.wheel_track;

    // 逆运动学: 目标线速度 / 角速度 -> 左右轮线速度 -> 左右轮角速度
    const float left_linear =
        target_velocity_.linear - target_velocity_.angular * half_track;
    const float right_linear =
        target_velocity_.linear + target_velocity_.angular * half_track;

    const float left_wheel_target = left_linear / mechanical_.wheel_radius;
    const float right_wheel_target = right_linear / mechanical_.wheel_radius;

    // 轮角速度 -> 电机轴目标角速度, 再交给单电机速度环
    left_speed_.SetNowSpeed(left_motor * mechanical_.left_direction);
    left_speed_.SetTargetSpeed(left_wheel_target * mechanical_.gear_ratio *
                               mechanical_.left_direction);
    left_speed_.TimerUpdateCallback(dt_s);

    right_speed_.SetNowSpeed(right_motor * mechanical_.right_direction);
    right_speed_.SetTargetSpeed(right_wheel_target * mechanical_.gear_ratio *
                                mechanical_.right_direction);
    right_speed_.TimerUpdateCallback(dt_s);
}

} // namespace mod
