/**
 * @file    dev_motor.cpp
 * @author  lyh
 * @date    2026-11-28
 * @brief   有刷直流电机驱动实现
 */
#include "dev_motor.h"

namespace dev
{

namespace
{

constexpr float kMinDuty = -1.0f;
constexpr float kMaxDuty = 1.0f;

} // namespace

// ----------------------------- MotorBase -----------------------------

float MotorBase::ClampDuty(float duty)
{
    if (duty < kMinDuty)
    {
        return kMinDuty;
    }
    if (duty > kMaxDuty)
    {
        return kMaxDuty;
    }
    return duty;
}

void MotorBase::SetDuty(float duty)
{
    // 只保存目标值, 实际写入留给定时回调
    target_duty_ = duty;
    duty_pending_ = true;
}

void MotorBase::TimerUpdateCallback()
{
    if (!duty_pending_)
    {
        return;
    }

    duty_pending_ = false;
    ApplyDuty(ClampDuty(target_duty_));
}

/**
 * @brief 按高电平占比写 PWM 比较值
 *
 * MSPM0 EDGE_ALIGN 为递减计数, 高电平计数 = LOAD - CCV:
 *   CCV = round((1.0 - high_ratio) * period) - 1
 * high_ratio 为 0 时 CCV = LOAD (恒低), 为 1 时 CCV = 0 (恒高)。
 */
void MotorBase::SetPwmDuty(GPTIMER_Regs *timer,
                           DL_TIMER_CC_INDEX channel,
                           float high_ratio)
{
    const uint32_t load = DL_Timer_getLoadValue(timer);

    if (high_ratio <= 0.0f)
    {
        DL_Timer_setCaptureCompareValue(timer, load, channel);
        return;
    }
    if (high_ratio >= 1.0f)
    {
        DL_Timer_setCaptureCompareValue(timer, 0, channel);
        return;
    }

    const uint32_t period = load + 1u;
    int32_t compare = static_cast<int32_t>(
        ((1.0f - high_ratio) * static_cast<float>(period)) + 0.5f) - 1;

    if (compare < 0)
    {
        compare = 0;
    }
    if (compare > static_cast<int32_t>(load))
    {
        compare = static_cast<int32_t>(load);
    }

    DL_Timer_setCaptureCompareValue(timer, static_cast<uint32_t>(compare), channel);
}

// ------------------------------- At8236 -------------------------------

At8236::At8236(GPTIMER_Regs *in1_timer, DL_TIMER_CC_INDEX in1_channel,
               GPTIMER_Regs *in2_timer, DL_TIMER_CC_INDEX in2_channel)
    : in1_timer_(in1_timer), in1_channel_(in1_channel),
      in2_timer_(in2_timer), in2_channel_(in2_channel)
{
}

At8236::At8236(const At8236Pins &pins)
    : At8236(pins.in1_timer, pins.in1_channel,
             pins.in2_timer, pins.in2_channel)
{
}

void At8236::Init()
{
    Coast();
}

/**
 * @brief 按占空比设置方向与慢衰减 PWM
 *
 * duty > 0: IN1 恒高, IN2 高占比 1 - duty(低电平为驱动, 高电平两 IN 同高刹车)
 * duty < 0: IN2 恒高, IN1 高占比 1 - |duty|
 * duty = 0: 滑行(两 IN 恒低)
 */
void At8236::ApplyDuty(float duty)
{
    if (duty > 0.0f)
    {
        SetPwmDuty(in1_timer_, in1_channel_, 1.0f);
        SetPwmDuty(in2_timer_, in2_channel_, 1.0f - duty);
    }
    else if (duty < 0.0f)
    {
        SetPwmDuty(in1_timer_, in1_channel_, 1.0f + duty);
        SetPwmDuty(in2_timer_, in2_channel_, 1.0f);
    }
    else
    {
        Coast();
    }
}

void At8236::Brake()
{
    // 刹车后不再响应旧的目标值
    target_duty_ = 0.0f;
    duty_pending_ = false;

    // IN1 = IN2 = 1 为刹车
    SetPwmDuty(in1_timer_, in1_channel_, 1.0f);
    SetPwmDuty(in2_timer_, in2_channel_, 1.0f);
}

void At8236::Coast()
{
    // 滑行后不再响应旧的目标值
    target_duty_ = 0.0f;
    duty_pending_ = false;

    // IN1 = IN2 = 0 为滑行
    SetPwmDuty(in1_timer_, in1_channel_, 0.0f);
    SetPwmDuty(in2_timer_, in2_channel_, 0.0f);
}

// ------------------------ MotorSpeedController ------------------------

MotorSpeedController::MotorSpeedController(MotorBase &motor)
    : motor_(motor)
{
}

void MotorSpeedController::Init(const alg::PidParameters &param)
{
    pid_.Init(param);
    motor_.Init();
    now_rad_s_ = 0.0f;
    initialized_ = true;
}

void MotorSpeedController::SetPidParameters(const alg::PidParameters &param)
{
    pid_.SetParameters(param);
}

void MotorSpeedController::SetTargetSpeed(float target_rad_s)
{
    // 只保存目标值, 下一次 Update() 才参与计算
    target_rad_s_ = target_rad_s;
}

float MotorSpeedController::GetTargetSpeed() const
{
    return target_rad_s_;
}

void MotorSpeedController::SetNowSpeed(float now_rad_s)
{
    // 只保存当前角速度, 下一次 TimerUpdateCallback() 才参与计算
    now_rad_s_ = now_rad_s;
}

float MotorSpeedController::GetNowSpeed() const
{
    return now_rad_s_;
}

void MotorSpeedController::TimerUpdateCallback(float dt_s)
{
    if (!initialized_)
    {
        return;
    }

    pid_.SetTarget(target_rad_s_);
    pid_.SetNow(now_rad_s_);
    pid_.TimerCalculateCallback(dt_s);

    // PID 输出 ±kPidOutputFullScale 量纲 -> 占空比 ±1.0
    motor_.SetDuty(pid_.GetOut() / kPidOutputFullScale);
    motor_.TimerUpdateCallback();
}

void MotorSpeedController::Reset()
{
    // 只清 PID 运行时状态, 目标速度保持不变
    pid_.Reset();
}

float MotorSpeedController::GetOutput() const
{
    return pid_.GetOut() / kPidOutputFullScale;
}

} // namespace dev
