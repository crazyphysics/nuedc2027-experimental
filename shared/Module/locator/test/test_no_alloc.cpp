/**
* @file test_no_alloc.cpp
* @author lyh
* @date 2026-10-30
* @brief 验证两状态定位循环在禁用 Eigen 堆分配后仍可长时间运行
*/

// 必须在包含任何 Eigen 头文件之前定义, 才会启用 set_is_malloc_allowed 检查
#ifndef EIGEN_RUNTIME_NO_MALLOC
#define EIGEN_RUNTIME_NO_MALLOC
#endif

#include <gtest/gtest.h>

#include <Eigen/Core>

#include "locator/position/locator.h"

namespace
{

// 静止零输入: 触发静止判定、零偏更新与噪声窗口
bool ReadZeroEncoder(void* context, locator::sensor::EncoderSample* sample)
{
    (void)context;
    sample->vx = 0.0f;
    sample->vy = 0.0f;
    sample->omega = 0.0f;
    return true;
}

bool ReadZeroImu(void* context, locator::sensor::ImuSample* sample)
{
    (void)context;
    sample->ax = 0.0f;
    sample->ay = 0.0f;
    sample->gz = 0.0f;
    return true;
}

// 运动输入: 走预测 + 平移路径
bool ReadMovingEncoder(void* context, locator::sensor::EncoderSample* sample)
{
    (void)context;
    sample->vx = 0.3f;
    sample->vy = 0.0f;
    sample->omega = 0.2f;
    return true;
}

bool ReadMovingImu(void* context, locator::sensor::ImuSample* sample)
{
    (void)context;
    sample->ax = 0.0f;
    sample->ay = 0.0f;
    sample->gz = 0.2f;
    return true;
}

} // namespace

TEST(NoAlloc, TenThousandStepsWithoutHeap)
{
    locator::sensor::Encoder encoder;
    encoder.Bind(&ReadZeroEncoder);
    locator::sensor::Imu imu;
    imu.Bind(&ReadZeroImu);

    locator::position::Locator locator(&encoder, &imu);
    locator::position::Config config;
    locator.Init(config);
    ASSERT_TRUE(locator.IsInitialized());

    bool all_steps_ok = true;

    // 关闭堆分配后运行; 循环内不能调用会分配的 gtest 断言
    Eigen::internal::set_is_malloc_allowed(false);
    for (int i = 0; i < 10000; ++i)
    {
        if (!locator.Step(0.001f))
        {
            all_steps_ok = false;
            break;
        }
    }
    Eigen::internal::set_is_malloc_allowed(true);

    EXPECT_TRUE(all_steps_ok);
    EXPECT_TRUE(locator.GetOutput().valid);
    EXPECT_TRUE(locator.GetHealth().stationary);
}

TEST(NoAlloc, MovingWithoutHeap)
{
    locator::sensor::Encoder encoder;
    encoder.Bind(&ReadMovingEncoder);
    locator::sensor::Imu imu;
    imu.Bind(&ReadMovingImu);

    locator::position::Locator locator(&encoder, &imu);
    locator::position::Config config;
    locator.Init(config);
    ASSERT_TRUE(locator.IsInitialized());

    bool all_steps_ok = true;

    Eigen::internal::set_is_malloc_allowed(false);
    for (int i = 0; i < 1000; ++i)
    {
        if (!locator.Step(0.001f))
        {
            all_steps_ok = false;
            break;
        }
    }
    Eigen::internal::set_is_malloc_allowed(true);

    EXPECT_TRUE(all_steps_ok);
    EXPECT_TRUE(locator.GetOutput().valid);
    EXPECT_FALSE(locator.GetHealth().stationary);
}
