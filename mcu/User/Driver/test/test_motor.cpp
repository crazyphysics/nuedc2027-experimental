/**
 * @file test_motor.cpp
 * @author lyh
 * @date 2026-12-18
 * @brief 电机 + 编码器定时测试(固件自己驱动和计时, 避免运动中被 J-Link halt)
 *
 * 用法: 用 J-Link 写 motor_test_cmd = 1~12, 固件在 TaskLoop 中执行一个用例:
 *       coast 两路 -> 记录编码器初值 -> 按占空比驱动 1.5 s -> coast -> 记录终值。
 *       完成后置 motor_test_done = 1 并清 motor_test_cmd。
 * 用例顺序: A 正/反 20%/50%/100%, B 正/反 20%/50%/100%。
 */
#include "ti_msp_dl_config.h"

#include "bsp.h"
#include "dev_motor.h"
#include "dev_qei.h"
#include "drv_systick.h"

extern "C"
{
volatile uint32_t motor_test_cmd = 0;       // 写入 1~12 触发一个用例, 0 表示空闲
volatile uint32_t motor_test_done = 1;      // 1 = 当前无测试在执行
volatile uint32_t motor_test_case = 0;      // 最近一次执行的用例号
volatile uint32_t motor_test_elapsed_ms = 0; // 驱动阶段实际用时
volatile int32_t motor_test_e1_before = 0;
volatile int32_t motor_test_e1_after = 0;
volatile int32_t motor_test_e2_before = 0;
volatile int32_t motor_test_e2_after = 0;
volatile uint32_t motor_test_e1_err_before = 0;
volatile uint32_t motor_test_e1_err_after = 0;
volatile uint32_t motor_test_e2_err_before = 0;
volatile uint32_t motor_test_e2_err_after = 0;

// PID 定速测试: 写 motor_pid_cmd = 1 触发, 记录 200 点(10 ms/点)
volatile uint32_t motor_pid_cmd = 0;
volatile uint32_t motor_pid_done = 1;
volatile int32_t motor_pid_req_mr = 10000;     // 请求目标角速度, mrad/s(可在 J-Link 中修改)
volatile int32_t motor_pid_target_mr = 0;      // 本次实际目标角速度, mrad/s
volatile int32_t motor_pid_now_mr[200] = {};   // 实测角速度, mrad/s
volatile int32_t motor_pid_out_milli[200] = {}; // PID 输出(占空比), 千分比
}

namespace
{

constexpr uint32_t kMotorRunMs = 1500u;

// PID 定速测试参数: 采样周期 10 ms, 200 点 = 2 s
constexpr uint32_t kPidSamples = 200u;
constexpr float kPidDtS = 0.01f;
constexpr float kPidCountsPerRev = 1560.0f;  // 13 线 x 4 倍频 x 减速比 30

/**
 * @brief A 路闭环定速测试, 记录速度与 PID 输出轨迹
 */
void RunPidSpeedTest(void)
{
    motor_b.Coast();
    motor_a.Coast();
    SysTick_DelayMs(5u);

    encoder_e1.SetCountsPerRev(kPidCountsPerRev);
    // 同步 last_count_, 避免首次把上电以来的累计计数当成瞬时速度
    encoder_e1.TimerUpdateCallback(kPidDtS);
    encoder_e1.TimerUpdateCallback(kPidDtS);

    static dev::MotorSpeedController controller(motor_a);
    alg::PidParameters param{};
    param.k_p = 0.03f;
    param.k_i = 0.15f;
    param.k_d = 0.0f;
    param.k_f = 0.0f;
    param.out_max = 0.5f;
    param.i_out_max = 0.4f;
    param.d_t = kPidDtS;
    controller.Init(param);
    const float target_rad_s = static_cast<float>(motor_pid_req_mr) / 1000.0f;
    controller.SetTargetSpeed(target_rad_s);

    motor_pid_target_mr = motor_pid_req_mr;

    for (uint32_t i = 0; i < kPidSamples; ++i)
    {
        encoder_e1.TimerUpdateCallback(kPidDtS);
        controller.SetNowSpeed(encoder_e1.GetSpeedRad());
        controller.TimerUpdateCallback(kPidDtS);

        motor_pid_now_mr[i] = static_cast<int32_t>(encoder_e1.GetSpeedRad() * 1000.0f);
        motor_pid_out_milli[i] = static_cast<int32_t>(controller.GetOutput() * 1000.0f);
        SysTick_DelayMs(10u);
    }

    motor_a.Coast();
    motor_pid_done = 1u;
}

struct MotorTestCase
{
    bool is_motor_b;
    float duty;
};

constexpr MotorTestCase kMotorCases[] =
{
    {false,  0.2f}, {false, -0.2f}, {false,  0.5f}, {false, -0.5f}, {false,  1.0f}, {false, -1.0f},
    {true,   0.2f}, {true,  -0.2f}, {true,   0.5f}, {true,  -0.5f}, {true,   1.0f}, {true,  -1.0f},
};

constexpr uint32_t kMotorCaseCount = sizeof(kMotorCases) / sizeof(kMotorCases[0]);

/**
 * @brief 记录当前编码器计数与非法跳变次数
 */
void SnapshotEncoders(volatile int32_t &e1, volatile int32_t &e2,
                      volatile uint32_t &e1_err, volatile uint32_t &e2_err)
{
    e1 = encoder_e1.GetCount();
    e2 = encoder_e2.GetCount();
    e1_err = encoder_e1.GetErrorCount();
    e2_err = encoder_e2.GetErrorCount();
}

} // namespace

/**
 * @brief 在 TaskLoop 中轮询执行电机测试命令
 */
extern "C" void MotorTestLoop(void)
{
    if (motor_pid_cmd != 0u)
    {
        motor_pid_cmd = 0u;
        motor_pid_done = 0u;
        RunPidSpeedTest();
        return;
    }

    const uint32_t cmd = motor_test_cmd;
    if (cmd == 0u)
    {
        return;
    }

    motor_test_cmd = 0u;
    if (cmd > kMotorCaseCount)
    {
        return;
    }

    motor_test_done = 0u;
    motor_test_case = cmd;
    const MotorTestCase &tc = kMotorCases[cmd - 1u];

    motor_a.Coast();
    motor_b.Coast();
    SysTick_DelayMs(5u);

    SnapshotEncoders(motor_test_e1_before, motor_test_e2_before,
                     motor_test_e1_err_before, motor_test_e2_err_before);

    const uint32_t start_ms = static_cast<uint32_t>(SysTick_GetCurrentTimeMs());
    if (tc.is_motor_b)
    {
        motor_b.SetDuty(tc.duty);
        motor_b.TimerUpdateCallback();
    }
    else
    {
        motor_a.SetDuty(tc.duty);
        motor_a.TimerUpdateCallback();
    }

    SysTick_DelayMs(kMotorRunMs);

    motor_a.Coast();
    motor_b.Coast();

    motor_test_elapsed_ms = static_cast<uint32_t>(SysTick_GetCurrentTimeMs()) - start_ms;
    SnapshotEncoders(motor_test_e1_after, motor_test_e2_after,
                     motor_test_e1_err_after, motor_test_e2_err_after);

    motor_test_done = 1u;
}
