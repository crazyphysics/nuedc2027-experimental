/**
 * @file test_icm42670.cpp
 * @author lyh
 * @date 2026-11-29
 * @brief ICM-42670-P 驱动硬件自检(阻塞版)
 *
 * 由 TaskInit() 通过弱符号 ImuTestInit() 调用, 一次性跑完;
 * 结果写入 icm_test_* 全局变量, 用 J-Link 读内存查看。
 *
 * 测试流程:
 *     1. Init() 阻塞初始化
 *     2. ReadRegister(0x75) 读 WHO_AM_I, 期望 0x67
 *     3. 连续 Read() 采样 500 ms
 */
#include "ti_msp_dl_config.h"

#include "bsp.h"
#include "dev_icm42670.h"
#include "drv_systick.h"

// ---------------------------------------------------------------------------
// 结果存储 (J-Link 直接读)
// ---------------------------------------------------------------------------
extern "C"
{
volatile uint32_t icm_test_done = 0;
volatile uint32_t icm_init_ready = 0;     // 1 = 初始化完成
volatile uint32_t icm_init_status = 0;    // Init() 返回的 Status 枚举值
volatile uint32_t icm_init_ms = 0;        // Init() 耗时
volatile uint32_t icm_who_status = 0;     // 读 WHO_AM_I 的 Status
volatile uint32_t icm_who_value = 0;      // WHO_AM_I 值, 期望 0x67
volatile uint32_t icm_data_count = 0;     // 收到的数据帧数
volatile int32_t icm_ax = 0;              // m/s^2 * 1000
volatile int32_t icm_ay = 0;
volatile int32_t icm_az = 0;
volatile int32_t icm_gx = 0;              // rad/s * 1000
volatile int32_t icm_gy = 0;
volatile int32_t icm_gz = 0;
volatile int32_t icm_temp_mc = 0;         // 毫摄氏度
}

namespace
{

uint32_t NowMs()
{
    return static_cast<uint32_t>(SysTick_GetCurrentTimeMs());
}

} // namespace

extern "C" void ImuTestInit(void)
{
    // ---------------- 1. 阻塞初始化 ----------------
    const uint32_t start = NowMs();
    const dev::ICM42670::Status init_status = imu.Init();
    icm_init_ms = NowMs() - start;
    icm_init_status = static_cast<uint32_t>(init_status);
    icm_init_ready = imu.IsReady() ? 1u : 0u;

    if (icm_init_ready == 0u)
    {
        icm_test_done = 1u;
        return;
    }

    // ---------------- 2. WHO_AM_I ----------------
    uint8_t who_am_i = 0;
    icm_who_status = static_cast<uint32_t>(imu.ReadRegister(0x75u, who_am_i));
    icm_who_value = who_am_i;

    // ---------------- 3. 连续采样 500 ms ----------------
    const uint32_t data_start = NowMs();
    while ((NowMs() - data_start) < 500u)
    {
        if (imu.Read() == dev::ICM42670::Status::kOk)
        {
            dev::ICM42670::Data data{};
            if (imu.GetData(data))
            {
                icm_ax = static_cast<int32_t>(data.ax * 1000.0f);
                icm_ay = static_cast<int32_t>(data.ay * 1000.0f);
                icm_az = static_cast<int32_t>(data.az * 1000.0f);
                icm_gx = static_cast<int32_t>(data.gx * 1000.0f);
                icm_gy = static_cast<int32_t>(data.gy * 1000.0f);
                icm_gz = static_cast<int32_t>(data.gz * 1000.0f);
                icm_temp_mc = static_cast<int32_t>(data.temp * 1000.0f);
                ++icm_data_count;
            }
        }
        SysTick_DelayMs(2u);
    }

    icm_test_done = 1u;
}

