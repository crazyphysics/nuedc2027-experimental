/**
 * @file    dev_motor.h
 * @author  lyh
 * @date    2026-11-28
 * @brief   有刷直流电机驱动: MotorBase 抽象 + AT8236 实现
 *
 * 本层只接收 GPIO / 定时器句柄, 不引用任何 BSP 或板级宏。
 * 每路电机对应一个对象, 具体芯片与接线由上层决定。
 */
#ifndef DEV_MOTOR_H
#define DEV_MOTOR_H

#include "ti_msp_dl_config.h"
#include "alg_pid.h"

namespace dev
{

// AT8236 单路硬件接口: IN1/IN2 直接作为 PWM 输入(芯片无独立 PWM 脚)
// 每个 IN 引脚各接一个定时器 PWM 通道, 通过 IN1/IN2 实现方向与慢衰减调速
struct At8236Pins
{
    GPTIMER_Regs *in1_timer;
    DL_TIMER_CC_INDEX in1_channel;
    GPTIMER_Regs *in2_timer;
    DL_TIMER_CC_INDEX in2_channel;
};

class MotorBase
{
public:
    virtual ~MotorBase() = default;

    virtual void Init() = 0;

    // 设置目标占空比, 异步生效
    // duty 范围 -1.0 到 1.0; 正负表示方向, 绝对值表示占空比; 0 表示滑行
    // 只保存目标值, 下一次 TimerUpdateCallback() 时才限幅并写入硬件
    void SetDuty(float duty);

    // 周期回调, 由上层在定时中断或主循环中调用
    void TimerUpdateCallback();

    virtual void Brake() = 0;
    virtual void Coast() = 0;

protected:
    MotorBase() = default;

    // 将目标占空比写入硬件, 由 TimerUpdateCallback() 调用
    virtual void ApplyDuty(float duty) = 0;

    // 占空比限幅, 范围 -1.0 到 1.0
    // 后续如果新增 alg_math.h, 可统一迁移过去
    static float ClampDuty(float duty);

    // high_ratio 范围 0 到 1, 1 为恒高, 0 为恒低
    static void SetPwmDuty(GPTIMER_Regs *timer,
                           DL_TIMER_CC_INDEX channel,
                           float high_ratio);

    float target_duty_ = 0.0f;   // SetDuty() 写入的目标值, 未限幅
    bool duty_pending_ = false;  // 目标值有更新, 等待定时回调处理
};

// AT8236 单路电机驱动
// 采用慢衰减, IN1/IN2 直接输出 PWM:
//   正转: IN1 恒高, IN2 高占比 = 1 - duty(低电平期间驱动, 高电平期间两 IN 同高刹车)
//   反转: IN2 恒高, IN1 高占比 = 1 - |duty|
//   滑行: IN1 = IN2 恒低; 刹车: IN1 = IN2 恒高
class At8236 : public MotorBase
{
public:
    // 逐字段构造
    At8236(GPTIMER_Regs *in1_timer, DL_TIMER_CC_INDEX in1_channel,
           GPTIMER_Regs *in2_timer, DL_TIMER_CC_INDEX in2_channel);

    // 结构体构造, 与逐字段构造等价
    explicit At8236(const At8236Pins &pins);

    At8236() = delete;
    At8236 &operator=(const At8236 &) = delete;

    void Init() override;

    // 刹车: IN1 = IN2 = 1
    void Brake() override;

    // 滑行: IN1 = IN2 = 0
    void Coast() override;

protected:
    void ApplyDuty(float duty) override;

private:
    GPTIMER_Regs *in1_timer_;
    DL_TIMER_CC_INDEX in1_channel_;
    GPTIMER_Regs *in2_timer_;
    DL_TIMER_CC_INDEX in2_channel_;
};

// 电机闭环速控: 外部提供当前角速度, 类内只做 PID 计算并写入电机
// 速度单位统一为 rad/s, 控制周期由 Update() 的 dt 参数决定
class MotorSpeedController
{
public:
    // PID 输出量纲: ±kPidOutputFullScale 对应满占空比 ±1.0
    // 例如 kp = 16.384 表示 1 rad/s 误差输出 16.384(即 0.001 占空比)
    static constexpr float kPidOutputFullScale = 16384.0f;

    explicit MotorSpeedController(MotorBase &motor);

    // 初始化电机与 PID
    // param.out_max / i_out_max 使用 PID 输出量纲(±kPidOutputFullScale 为满占空比)
    void Init(const alg::PidParameters &param);

    // 在线更新 PID 参数, 不清空积分与控制器状态(调试模式用)
    void SetPidParameters(const alg::PidParameters &param);

    // 目标角速度, 单位 rad/s
    void SetTargetSpeed(float target_rad_s);

    float GetTargetSpeed() const;

    // 当前角速度, 单位 rad/s; 只保存, 不触发计算
    void SetNowSpeed(float now_rad_s);

    float GetNowSpeed() const;

    // 每个控制周期调用一次, 使用 SetNowSpeed() 保存的值参与 PID 计算
    // dt_s: 距上次调用的时间, 单位秒; 传 0 时沿用 PID 内部上次的采样周期
    void TimerUpdateCallback(float dt_s);

    // 清空 PID 状态, 保留目标速度和参数
    void Reset();

    // 当前 PID 输出, 换算为占空比 -1 ~ 1
    float GetOutput() const;

private:
    MotorBase &motor_;
    alg::Pid pid_;
    float target_rad_s_ = 0.0f;
    float now_rad_s_ = 0.0f;
    bool initialized_ = false;
};

} // namespace dev

#endif // DEV_MOTOR_H
