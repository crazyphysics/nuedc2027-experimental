#ifndef ACTUATOR_ACTUATOR_H_
#define ACTUATOR_ACTUATOR_H_

#include "actuator/speed_planner.h"

namespace actuator
{

// 执行器限值（速度单位 m/s，角速度 rad/s，加速度 m/s²、rad/s²）
struct Limits
{
    float min_speed = 0.0f;
    float max_speed = 0.5f;
    float max_acceleration = 0.5f;
    float max_deceleration = 1.0f;
    float max_omega = 1.0f;
    float max_omega_acceleration = 2.0f;
};

// 可直接交给差速底盘的线速度/角速度目标
struct Targets
{
    float linear = 0.0f;
    float angular = 0.0f;
};

// 执行器：接收曲率 κ（通过 setter 传入，不依赖 path_tracker），
// 输出经加速度限幅斜坡后的 {linear, angular}。
class Actuator
{
public:
    Actuator() = default;
    explicit Actuator(const Limits& limits);

    // 外部可设置任意值；非法/越界值会被消毒，不会原样生效
    void SetLimits(const Limits& limits);
    void SetTargetSpeed(float speed);
    // κ 为正表示左转；非有限值按 0（直行）处理
    void SetCurvature(float kappa);

    // 每拍调用：线速度与角速度都按各自的加速度限幅斜坡逼近目标
    Targets Update(float dt);

    // 最近一次输出
    Targets current() const;

private:
    SpeedPlanner speed_;
    Limits limits_;
    float kappa_ = 0.0f;
    float omega_ = 0.0f;
};

}  // namespace actuator

#endif  // ACTUATOR_ACTUATOR_H_
