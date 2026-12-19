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
#include "mod_speed_filter.h"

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
        float max_linear_velocity = 0.6f;
        float max_angular_velocity = 3.0f;
    };

    // 底盘模式
    enum class Mode
    {
        kNormal = 0,
        kDebug,
    };

    // 不传 limit 时使用 Limit 的默认值
    Chassis(dev::MotorBase &motor_left_speed, dev::MotorBase &motor_right_speed,
            dev::QuadratureDecoder &encoder_left,
            dev::QuadratureDecoder &encoder_right,
            const Mechanical &mechanical);

    Chassis(dev::MotorBase &motor_left_speed, dev::MotorBase &motor_right_speed,
            dev::QuadratureDecoder &encoder_left,
            dev::QuadratureDecoder &encoder_right,
            const Mechanical &mechanical,
            const Limit &limit);

    Chassis() = delete;
    Chassis &operator=(const Chassis &) = delete;

    // 初始化两个速度环与编码器换算参数; pid_param 的输出量纲见 MotorSpeedController(±32767=满占空比)
    // mode: kNormal 正常遥控指令; kDebug 忽略 SetTarget, 由 J-Link 读写
    //       chassis_dbg_* 变量直接调 PID 与目标速度
    void Init(const alg::PidParameters &pid_param, Mode mode = Mode::kNormal);

    // 归一化目标指令: linear / angular 范围 -1 ~ +1, 内部按 Limit 映射到最大速度
    // (0 -> 0, 1 -> max_linear_velocity / max_angular_velocity, 符号保留方向)
    void SetTarget(float linear, float angular);
    void SetTargetLinear(float linear);
    void SetTargetAngular(float angular);

    const ChassisVelocity &GetTargetVelocity() const;
    const ChassisVelocity &GetNowVelocity() const;

    // 左右轮编码器线速度, 单位 m/s, 底盘前进为正; 最近一次 TimerUpdateCallback 的结果
    float GetLeftWheelVelocity() const { return left_wheel_velocity_; }
    float GetRightWheelVelocity() const { return right_wheel_velocity_; }

    // 最大速度配置(归一化目标 ±1 对应的物理速度)
    const Limit &GetLimit() const { return limit_; }

    // 堵转/电机异常判定阈值
    struct StallConfig
    {
        float duty_threshold = 0.5f;      // |PID 输出占空比| 超过该值, 0~1
        float speed_threshold = 1.0f;    // |电机轴角速度| 低于该值, rad/s
        uint32_t duration_ms = 1000;       // 条件持续时间超过该值, ms
    };

    // 配置堵转判定阈值; 三个阈值同时满足超过持续时间才判定堵转
    void SetStallConfig(const StallConfig &config);
    const StallConfig &GetStallConfig() const { return stall_config_; }

    bool IsLeftStalled() const { return left_stalled_; }
    bool IsRightStalled() const { return right_stalled_; }

    // 每个控制周期调用一次, dt_s 单位秒
    void TimerUpdateCallback(float dt_s);

private:
    // 调试模式控制周期: 从 chassis_dbg_* 读参数/目标并写回遥测
    void UpdateDebug(float dt_s, float motor_left_speed, float motor_right_speed);

    // 按占空比/速度/持续时间更新左右轮堵转状态
    void UpdateStall(float dt_s);

    dev::MotorSpeedController motor_left_speed_;
    dev::MotorSpeedController motor_right_speed_;
    dev::QuadratureDecoder &encoder_left_;
    dev::QuadratureDecoder &encoder_right_;

    Mechanical mechanical_;
    Limit limit_;
    Mode mode_ = Mode::kNormal;
    bool debug_running_ = false;   // 调试模式下 PID 是否处于运行状态
    SpeedFilter encoder_left_filter_;   // 左轮编码器速度滤波
    SpeedFilter encoder_right_filter_;  // 右轮编码器速度滤波
    ChassisVelocity target_velocity_{};
    ChassisVelocity now_velocity_{};
    float left_wheel_velocity_ = 0.0f;    // 左轮线速度, m/s
    float right_wheel_velocity_ = 0.0f;   // 右轮线速度, m/s
    StallConfig stall_config_{};          // 堵转判定阈值
    float left_stall_s_ = 0.0f;           // 左轮堵转条件累计时间, s
    float right_stall_s_ = 0.0f;          // 右轮堵转条件累计时间, s
    bool left_stalled_ = false;           // 左轮当前是否判定堵转
    bool right_stalled_ = false;          // 右轮当前是否判定堵转
};

} // namespace mod

#endif // MOD_CHASSIS_H
