#include "interact/interact.h"

#include <cmath>

namespace interact
{

Interact::Interact()
{
    encoder_.Bind(&Interact::ReadEncoder, this);
    imu_.Bind(&Interact::ReadImu, this);
    locator_.SetSources(&encoder_, &imu_);
    SetConfig(Config{});
}

void Interact::SetConfig(const Config& config)
{
    lookahead_distance_ =
        (std::isfinite(config.lookahead_distance) && config.lookahead_distance > 0.0f)
            ? config.lookahead_distance
            : 0.5f;
    actuator_.SetLimits(config.actuator);
    locator_.Init(config.locator);
    tracking_started_ = false;
}

void Interact::SetInputs(const Inputs& inputs)
{
    inputs_ = inputs;
}

void Interact::SetTargetSpeed(float speed)
{
    target_speed_ = speed;
    actuator_.SetTargetSpeed(speed);
}

void Interact::SetPath(const common::Path* path)
{
    path_ = path;
    tracking_started_ = false;
    if (path != nullptr)
    {
        // 重新设置路径时恢复目标速度（跑完时它已被清零）
        actuator_.SetTargetSpeed(target_speed_);
    }
}

void Interact::Tick(float dt)
{
    // 1. 定位：两状态 KF（陀螺航向）+ 编码器平移
    if (locator_.Step(dt))
    {
        const locator::position::Output output = locator_.GetOutput();
        pose_ = {output.px, output.py, output.theta};
    }

    // 2. 跟踪：有路径且尚未启动时，以当前位姿开始跟踪
    if (path_ != nullptr && !tracking_started_)
    {
        tracking_started_ = tracker_.Start(*path_, pose_);
    }

    float kappa = 0.0f;
    if (tracking_started_)
    {
        kappa = tracker_.Update(pose_, lookahead_distance_);
        if (tracker_.state() == path_tracker::TrackerState::kFinished)
        {
            // 路径跑完：目标线速度清零，由执行器按减速度斜坡停车
            actuator_.SetTargetSpeed(0.0f);
        }
    }

    // 3. 执行器：κ -> 目标线速度/角速度（内部做加速度限幅）
    actuator_.SetCurvature(kappa);
    const actuator::Targets targets = actuator_.Update(dt);
    output_.chassis.linear = targets.linear;
    output_.chassis.angular = targets.angular;
}

const Outputs& Interact::GetOutputs() const
{
    return output_;
}

const common::Pose& Interact::GetPose() const
{
    return pose_;
}

bool Interact::IsTracking() const
{
    return tracking_started_;
}

bool Interact::IsFinished() const
{
    return tracking_started_ && tracker_.state() == path_tracker::TrackerState::kFinished;
}

bool Interact::ReadEncoder(void* context, locator::sensor::EncoderSample* sample)
{
    const Interact* self = static_cast<const Interact*>(context);
    sample->vx = self->inputs_.encoder.linear;
    sample->vy = 0.0f;
    sample->omega = self->inputs_.encoder.angular;
    sample->timestamp_us = 0;
    return true;
}

bool Interact::ReadImu(void* context, locator::sensor::ImuSample* sample)
{
    const Interact* self = static_cast<const Interact*>(context);
    sample->ax = 0.0f;
    sample->ay = 0.0f;
    sample->gz = self->inputs_.gyro_z;
    sample->timestamp_us = 0;
    return true;
}

}  // namespace interact
