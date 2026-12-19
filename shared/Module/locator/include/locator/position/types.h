/**
* @file types.h
* @author lyh
* @date 2026-10-30
* @brief 两状态航向估计层的状态索引、输出与健康状态
*/

#ifndef LOCATOR_POSITION_TYPES_H_
#define LOCATOR_POSITION_TYPES_H_

#include <cstdint>

#include "kal_types.h"

namespace locator::position
{

/**
 * @brief 二维 KF 状态索引
 *
 * x = [theta, gyro_bias]^T
 *
 * 位置 (px, py) 不在 KF 状态里: 它由编码器速度与 KF 航向做航迹积分得到。
 */
enum StateIndex : int
{
    kTheta = 0,     // odom 系航向角 (rad)
    kGyroBias,      // 陀螺仪 Z 轴零偏 (rad/s)
    kStateDim,      // 状态维数
};

using StateVector = kalman::Vector<kStateDim>;

static_assert(kStateDim == 2, "position state must be 2-dimensional");

/**
 * @brief 对外输出
 *
 * px/py 为航迹推算位置；theta 为 KF 航向；vx 为最近一拍编码器纵向速度；
 * omega 为本次使用的角速度（静止时为 0）；valid 表示初始化且本拍数值有效。
 */
struct Output
{
    kalman::Scalar px = 0;          // ODOM X (m)
    kalman::Scalar py = 0;          // ODOM Y (m)
    kalman::Scalar theta = 0;       // 航向角 (rad), [-pi, pi)
    kalman::Scalar vx = 0;          // 编码器纵向速度 (m/s)
    kalman::Scalar omega = 0;       // 本次使用的角速度 (rad/s)
    kalman::Scalar gyro_bias = 0;   // 陀螺仪 Z 轴零偏估计 (rad/s)
    bool valid = false;             // 初始化成功且本拍数值有效
};

/**
 * @brief 运行健康状态
 *
 * 计数器只增不减, 便于上层观察长期异常; 数值错误恢复后 finite 会重新变 true。
 */
struct Health
{
    bool encoder_bound = false;          // 编码器读取回调已绑定
    bool imu_bound = false;              // IMU 读取回调已绑定
    bool finite = true;                  // 最近一拍状态/协方差是否有限
    bool stationary = false;             // 最近一拍是否判为静止
    std::uint32_t encoder_read_fail = 0; // 编码器读取失败次数
    std::uint32_t imu_read_fail = 0;     // IMU 读取失败次数
    std::uint32_t encoder_invalid = 0;   // 编码器样本含非有限值的次数
    std::uint32_t imu_invalid = 0;       // IMU 样本含非有限值的次数
    std::uint32_t bias_updates = 0;      // 静止零偏观测次数
};

} // namespace locator::position

#endif
