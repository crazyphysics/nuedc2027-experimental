#include "actuator/speed_planner.h"

#include <algorithm>
#include <cmath>

namespace actuator
{

namespace
{

// 非有限值保留 fallback；负值按 0 处理
float SanitizeNonNegative(float value, float fallback)
{
    if (!std::isfinite(value))
    {
        return fallback;
    }
    return value < 0.0f ? 0.0f : value;
}

float ClampSpeed(float speed, const SpeedPlanner::Limits& limits)
{
    if (!std::isfinite(speed))
    {
        return 0.0f;
    }
    return std::clamp(speed, limits.min_speed, limits.max_speed);
}

}  // namespace

SpeedPlanner::SpeedPlanner(const Limits& limits)
{
    SetLimits(limits);
}

void SpeedPlanner::SetLimits(const Limits& limits)
{
    Limits sanitized = limits_;
    sanitized.max_speed = SanitizeNonNegative(limits.max_speed, limits_.max_speed);
    sanitized.min_speed =
        std::isfinite(limits.min_speed) ? limits.min_speed : limits_.min_speed;
    if (sanitized.min_speed > sanitized.max_speed)
    {
        sanitized.min_speed = sanitized.max_speed;
    }
    sanitized.max_acceleration =
        SanitizeNonNegative(limits.max_acceleration, limits_.max_acceleration);
    sanitized.max_deceleration =
        SanitizeNonNegative(limits.max_deceleration, limits_.max_deceleration);
    limits_ = sanitized;

    // 限值收紧后，当前速度与目标不能留在范围外
    target_speed_ = ClampSpeed(target_speed_, limits_);
    current_speed_ = ClampSpeed(current_speed_, limits_);
}

void SpeedPlanner::SetTargetSpeed(float speed)
{
    target_speed_ = ClampSpeed(speed, limits_);
}

void SpeedPlanner::SetCurrentSpeed(float speed)
{
    current_speed_ = ClampSpeed(speed, limits_);
}

float SpeedPlanner::Update(float dt)
{
    if (!std::isfinite(dt) || dt <= 0.0f)
    {
        return current_speed_;
    }

    const float delta = target_speed_ - current_speed_;
    const float rate = delta > 0.0f ? limits_.max_acceleration : limits_.max_deceleration;
    const float step = rate * dt;
    if (std::fabs(delta) <= step)
    {
        current_speed_ = target_speed_;
    }
    else
    {
        current_speed_ += delta > 0.0f ? step : -step;
    }
    return current_speed_;
}

float SpeedPlanner::CurrentSpeed() const
{
    return current_speed_;
}

float SpeedPlanner::TargetSpeed() const
{
    return target_speed_;
}

}  // namespace actuator
