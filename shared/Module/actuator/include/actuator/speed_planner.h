#ifndef ACTUATOR_SPEED_PLANNER_H_
#define ACTUATOR_SPEED_PLANNER_H_

namespace actuator
{

// 线速度规划限值（单位：m/s、m/s²）
class SpeedPlanner
{
public:
    struct Limits
    {
        float min_speed = 0.0f;
        float max_speed = 0.5f;
        float max_acceleration = 0.5f;
        float max_deceleration = 1.0f;  // 幅值
    };

    SpeedPlanner() = default;
    explicit SpeedPlanner(const Limits& limits);

    // 外部可设置任意值；非法/越界值会被消毒，不会原样生效
    void SetLimits(const Limits& limits);
    void SetTargetSpeed(float speed);
    void SetCurrentSpeed(float speed);

    // 按加速度限幅的斜坡逼近目标，返回当前线速度；dt 非法时保持不变
    float Update(float dt);

    float CurrentSpeed() const;
    float TargetSpeed() const;

private:
    Limits limits_;
    float target_speed_ = 0.0f;
    float current_speed_ = 0.0f;
};

}  // namespace actuator

#endif  // ACTUATOR_SPEED_PLANNER_H_
