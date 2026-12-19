/**
* @file test_calibrator.cpp
* @author lyh
* @date 2026-10-30
* @brief 静止校准器测试: 陀螺零偏与加速度/陀螺方差
*/

#include <gtest/gtest.h>

#include "locator/position/calibrator.h"

TEST(Calibrator, EstimatesBiasAndVariance)
{
    // ax = 0,1,2,3,4 的均值为 2, 无偏方差为 2.5; gz 恒为 0.01
    locator::position::Calibrator calibrator;
    calibrator.Start(5);

    for (int i = 0; i < 5; ++i)
    {
        locator::sensor::ImuSample sample;
        sample.ax = static_cast<float>(i);
        sample.ay = 0.0f;
        sample.gz = 0.01f;
        const bool done = calibrator.Push(sample);
        EXPECT_EQ(done, (i == 4));
    }

    EXPECT_TRUE(calibrator.IsDone());
    EXPECT_NEAR(calibrator.GyroBias(), 0.01f, 1.0e-6f);
    EXPECT_NEAR(calibrator.GyroVariance(), 0.0f, 1.0e-6f);
    EXPECT_NEAR(calibrator.AccelVarianceX(), 2.5f, 1.0e-5f);
    EXPECT_NEAR(calibrator.AccelVarianceY(), 0.0f, 1.0e-6f);
}
