/**
* @file calibrator.h
* @author lyh
* @date 2026-10-30
* @brief 静止状态 IMU 零偏与噪声初值校准
*
* 只累计求和与平方和, 不保存样本序列, 不产生动态分配。
* 校准期间不运行 EKF, 结果由使用方写入 Config 或传给 Locator。
*/

#ifndef LOCATOR_POSITION_CALIBRATOR_H_
#define LOCATOR_POSITION_CALIBRATOR_H_

#include "kal_types.h"
#include "locator/sensor/types.h"

namespace locator::position
{

class Calibrator
{
public:
    /**
     * @brief 开始校准, 至少需要 2 个样本
     *
     * 会清空之前的累计量; sample_count <= 2 时按 2 处理。
     */
    void Start(int sample_count);

    /**
     * @brief 压入一个静止样本
     *
     * 调用前必须 Start(); 未开始时调用返回 false。
     *
     * @return 校准完成时返回 true
     */
    bool Push(const sensor::ImuSample& sample);

    bool IsDone() const { return done_; }

    kalman::Scalar GyroBias() const { return gyro_bias_; }

    kalman::Scalar GyroVariance() const { return gyro_variance_; }

    kalman::Scalar AccelVarianceX() const { return accel_variance_x_; }

    kalman::Scalar AccelVarianceY() const { return accel_variance_y_; }

private:
    /**
     * @brief 由累计和计算均值与无偏方差
     */
    void Finish();

    int target_ = 0;  // 目标样本数
    int count_ = 0;   // 已累计样本数
    bool done_ = false;

    // 使用 double 累计, 降低长序列求和误差
    double sum_gz_ = 0;
    double sum_gz_square_ = 0;
    double sum_ax_ = 0;
    double sum_ax_square_ = 0;
    double sum_ay_ = 0;
    double sum_ay_square_ = 0;

    kalman::Scalar gyro_bias_ = 0;
    kalman::Scalar gyro_variance_ = 0;
    kalman::Scalar accel_variance_x_ = 0;
    kalman::Scalar accel_variance_y_ = 0;
};

} // namespace locator::position

#endif
