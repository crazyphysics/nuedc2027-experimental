#include "actuator/actuator.h"

#include <algorithm>
#include <cmath>

namespace actuator
{

namespace
{

float SanitizeNonNegative(float value, float fallback)
{
    if (!std::isfinite(value))
    {
        return fallback;
    }
    return value < 0.0f ? 0.0f : value;
}

}  // namespace

Actuator::Actuator(const Limits& limits)
{
    SetLimits(limits);
}

void Actuator::SetLimits(const Limits& limits)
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
    sanitized.max_omega = SanitizeNonNegative(limits.max_omega, limits_.max_omega);
    sanitized.max_omega_acceleration =
        SanitizeNonNegative(limits.max_omega_acceleration, limits_.max_omega_acceleration);
    limits_ = sanitized;

    SpeedPlanner::Limits speed_limits;
    speed_limits.min_speed = limits_.min_speed;
    speed_limits.max_speed = limits_.max_speed;
    speed_limits.max_acceleration = limits_.max_acceleration;
    speed_limits.max_deceleration = limits_.max_deceleration;
    speed_.SetLimits(speed_limits);

    // 限值收紧后，角速度不能留在范围外
    omega_ = std::clamp(omega_, -limits_.max_omega, limits_.max_omega);
}

void Actuator::SetTargetSpeed(float speed)
{
    speed_.SetTargetSpeed(speed);
}

void Actuator::SetCurvature(float kappa)
{
    kappa_ = std::isfinite(kappa) ? kappa : 0.0f;
}

Targets Actuator::Update(float dt)
{
    const float linear = speed_.Update(dt);
    if (!std::isfinite(dt) || dt <= 0.0f)
    {
        return {linear, omega_};
    }

    // 差速底盘：ω = v·κ，并限制最大角速度
    const float omega_target = std::clamp(linear * kappa_, -limits_.max_omega, limits_.max_omega);
    const float delta = omega_target - omega_;
    const float step = limits_.max_omega_acceleration * dt;
    if (std::fabs(delta) <= step)
    {
        omega_ = omega_target;
    }
    else
    {
        omega_ += delta > 0.0f ? step : -step;
    }
    return {linear, omega_};
}

Targets Actuator::current() const
{
    return {speed_.CurrentSpeed(), omega_};
}

}  // namespace actuator
