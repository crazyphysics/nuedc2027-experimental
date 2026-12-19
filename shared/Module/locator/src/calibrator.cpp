/**
* @file calibrator.cpp
* @author lyh
* @date 2026-10-30
* @brief 静止状态 IMU 零偏与噪声初值校准实现
*/

#include "locator/position/calibrator.h"

#include <cmath>

namespace locator::position
{

namespace
{

// 无偏样本方差 (分母 count-1); 浮点抵消产生的负值钳到 0
kalman::Scalar UnbiasedVariance(double sum, double sum_square, int count)
{
    if (count < 2)
    {
        return 0;
    }

    const double inv_count = 1.0 / static_cast<double>(count);
    double variance =
        (sum_square - sum * sum * inv_count) / static_cast<double>(count - 1);
    if (variance < 0.0)
    {
        variance = 0.0;
    }
    return static_cast<kalman::Scalar>(variance);
}

// 累计和转均值
kalman::Scalar Mean(double sum, int count)
{
    if (count <= 0)
    {
        return 0;
    }
    return static_cast<kalman::Scalar>(sum / static_cast<double>(count));
}

} // namespace

void Calibrator::Start(int sample_count)
{
    target_ = sample_count > 2 ? sample_count : 2;
    count_ = 0;
    done_ = false;

    sum_gz_ = 0;
    sum_gz_square_ = 0;
    sum_ax_ = 0;
    sum_ax_square_ = 0;
    sum_ay_ = 0;
    sum_ay_square_ = 0;

    gyro_bias_ = 0;
    gyro_variance_ = 0;
    accel_variance_x_ = 0;
    accel_variance_y_ = 0;
}

bool Calibrator::Push(const sensor::ImuSample& sample)
{
    if (done_)
    {
        return true;
    }
    if (target_ <= 0)
    {
        return false;
    }

    // 同时累计均值与平方和, 完成后即可得到零偏与噪声方差
    const double gz = static_cast<double>(sample.gz);
    const double ax = static_cast<double>(sample.ax);
    const double ay = static_cast<double>(sample.ay);

    sum_gz_ += gz;
    sum_gz_square_ += gz * gz;
    sum_ax_ += ax;
    sum_ax_square_ += ax * ax;
    sum_ay_ += ay;
    sum_ay_square_ += ay * ay;
    ++count_;

    if (count_ >= target_)
    {
        Finish();
        return true;
    }
    return false;
}

void Calibrator::Finish()
{
    gyro_bias_ = Mean(sum_gz_, count_);
    gyro_variance_ = UnbiasedVariance(sum_gz_, sum_gz_square_, count_);
    accel_variance_x_ = UnbiasedVariance(sum_ax_, sum_ax_square_, count_);
    accel_variance_y_ = UnbiasedVariance(sum_ay_, sum_ay_square_, count_);
    done_ = true;
}

} // namespace locator::position
