/**
 * @file    mod_chassis.h
 * @author  lyh
 * @date    2026-11-28
 * @brief   差速底盘: 任务空间速度与左右轮速的换算及闭环
 */
#ifndef MOD_CHASSIS_H
#define MOD_CHASSIS_H

#include <cstdint>

#include "alg_pid.h"
#include "dev_motor.h"
#include "dev_qei.h"

namespace mod
{

// 底盘速度, 线速度 m/s, 角速度 rad/s, 逆时针为正
struct ChassisVelocity
{
    float linear = 0.0f;
    float angular = 0.0f;
};

class Chassis
{
public:
    // 差速底盘机械参数, 当前为占位值, 实际装配后按实物修改
    struct Mechanical
    {
        float wheel_radius = 0.0325f;   // 轮半径, m (65 mm 轮径)
        float wheel_track = 0.15f;      // 两轮中心距, m
        float gear_ratio = 30.0f;       // 电机到轮的减速比
        float encoder_lines = 13.0f;    // 编码器每转线数, 四倍频后为 lines * 4
        int8_t left_direction = 1;      // 左轮正方向系数, +1 或 -1
        int8_t right_direction = -1;    // 右轮正方向系数, +1 或 -1
    };

    struct Limit
    {
        float max_linear_velocity = 2.0f;
        float max_angular_velocity = 5.0f;
    };

    // 不传 limit 时使用 Limit 的默认值
    Chassis(dev::MotorBase &left_motor, dev::MotorBase &right_motor,
            dev::QuadratureDecoder &left_encoder,
            dev::QuadratureDecoder &right_encoder,
            const Mechanical &mechanical);

    Chassis(dev::MotorBase &left_motor, dev::MotorBase &right_motor,
            dev::QuadratureDecoder &left_encoder,
            dev::QuadratureDecoder &right_encoder,
            const Mechanical &mechanical,
            const Limit &limit);

    Chassis() = delete;
    Chassis &operator=(const Chassis &) = delete;

    // 初始化两个速度环与编码器换算参数; pid_param 的 out_max 应设为 1.0
    void Init(const alg::PidParameters &pid_param);

    // 目标速度: linear 为 m/s, angular 为 rad/s
    void SetTarget(float linear, float angular);
    void SetTargetLinear(float linear);
    void SetTargetAngular(float angular);

    const ChassisVelocity &GetTargetVelocity() const;
    const ChassisVelocity &GetNowVelocity() const;

    // 每个控制周期调用一次, dt_s 单位秒
    void TimerUpdateCallback(float dt_s);

private:
    dev::MotorSpeedController left_speed_;
    dev::MotorSpeedController right_speed_;
    dev::QuadratureDecoder &left_encoder_;
    dev::QuadratureDecoder &right_encoder_;

    Mechanical mechanical_;
    Limit limit_;
    ChassisVelocity target_velocity_{};
    ChassisVelocity now_velocity_{};
};

} // namespace mod

#endif // MOD_CHASSIS_H
