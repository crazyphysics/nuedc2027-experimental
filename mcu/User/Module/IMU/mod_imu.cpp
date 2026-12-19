/**
 * @file    mod_imu.cpp
 * @author  lyh
 * @date    2026-12-19
 * @brief   IMU 业务层实现
 */
#include "mod_imu.h"

#include "drv_systick.h"

namespace mod
{

Imu::Imu(dev::ICM42670 &imu)
    : imu_(imu)
{
}

bool Imu::Init(const dev::ICM42670::Configuration &config)
{
    gyro_bias_x_ = 0.0f;
    gyro_bias_y_ = 0.0f;
    gyro_bias_z_ = 0.0f;
    sum_gx_ = 0.0f;
    sum_gy_ = 0.0f;
    sum_gz_ = 0.0f;
    sample_count_ = 0;
    calibrated_ = false;
    data_ = {};

    if (imu_.Init(config) != dev::ICM42670::Status::kOk)
    {
        return false;
    }

    // 上电校准: 以 100 Hz 采 100 帧求陀螺仪零偏, 期间需保持静止
    uint32_t now_ms = static_cast<uint32_t>(SysTick_GetCurrentTimeMs());
    last_read_ms_ = now_ms;
    const uint32_t start_ms = now_ms;
    dev::ICM42670::Data sample{};

    while (!calibrated_ && static_cast<uint32_t>(now_ms - start_ms) < 1500u)
    {
        if (imu_.Read() == dev::ICM42670::Status::kOk && imu_.GetData(sample))
        {
            Update(sample);
        }
        SysTick_DelayMs(10);
        now_ms = static_cast<uint32_t>(SysTick_GetCurrentTimeMs());
    }

    last_read_ms_ = now_ms;
    return calibrated_;
}

bool Imu::TaskLoop()
{
    const uint32_t now_ms = static_cast<uint32_t>(SysTick_GetCurrentTimeMs());
    if (static_cast<uint32_t>(now_ms - last_read_ms_) < 10u)
    {
        return false;
    }
    last_read_ms_ = now_ms;

    if (imu_.Read() != dev::ICM42670::Status::kOk)
    {
        return false;
    }

    dev::ICM42670::Data sample{};
    if (!imu_.GetData(sample))
    {
        return false;
    }

    Update(sample);
    return calibrated_;
}

bool Imu::IsDeviceOk() const
{
    return imu_.GetStatus() == dev::ICM42670::Status::kOk;
}

void Imu::Update(const dev::ICM42670::Data &raw)
{
    if (!calibrated_)
    {
        // 上电静止采样: 累计陀螺仪三轴输出求平均作为零偏
        sum_gx_ += raw.gx;
        sum_gy_ += raw.gy;
        sum_gz_ += raw.gz;
        sample_count_++;

        if (sample_count_ >= kCalibrationSamples)
        {
            const float inv_count = 1.0f / static_cast<float>(kCalibrationSamples);
            gyro_bias_x_ = sum_gx_ * inv_count;
            gyro_bias_y_ = sum_gy_ * inv_count;
            gyro_bias_z_ = sum_gz_ * inv_count;
            calibrated_ = true;
        }

        // 校准期间原样输出, 供调用方观察进度
        data_ = raw;
        return;
    }

    dev::ICM42670::Data processed = raw;
    processed.gx -= gyro_bias_x_;
    processed.gy -= gyro_bias_y_;
    processed.gz -= gyro_bias_z_;
    data_ = ApplyFilter(processed);
}

dev::ICM42670::Data Imu::ApplyFilter(const dev::ICM42670::Data &data)
{
    // 预留位置: 后续低通滤波或姿态融合在此实现
    return data;
}

} // namespace mod
