/**
* @file config.h
* @author lyh
* @date 2026-10-30
* @brief 两状态 KF 配置与默认值
*
* 单位: s, rad, rad/s。
*
* 噪声初值只是可运行的占位值, 需要按实车陀螺与静止工况整定。
*/

#ifndef LOCATOR_POSITION_CONFIG_H_
#define LOCATOR_POSITION_CONFIG_H_

#include "kal_types.h"
#include "locator/position/types.h"

namespace locator::position
{

/**
 * @brief 默认初始协方差对角元 [theta, bias]
 *
 * 零偏初值方差故意给得较大: 允许第一次静止窗口在线学习零偏。
 */
inline StateVector DefaultInitialVariance()
{
    StateVector value = StateVector::Zero();
    value(kTheta) = 1.0e-4f;    // (0.01 rad)^2
    value(kGyroBias) = 1.0e-2f; // (0.1 rad/s)^2
    return value;
}

/**
 * @brief 两状态航向估计的完整配置
 *
 * 模型见 kalman.md:
 *   x = [theta, gyro_bias]
 *   运动:  theta += (gz - bias) * dt
 *   静止:  用 gz 直接观测 bias, 并冻结 theta
 */
struct Config
{
    kalman::Scalar period = 0.001f;  // 标称周期 (s), 供 Step() 无参版本使用

    StateVector initial_state = StateVector::Zero();          // [theta0, bias0]
    StateVector initial_variance = DefaultInitialVariance();  // P0 对角元

    // ---- 陀螺噪声 (rad/s) ----
    // 初值/回退值; 运行中会在静止窗口内动态估计并夹紧到 [min, max]。
    kalman::Scalar gyro_sigma = 0.01f;
    kalman::Scalar gyro_sigma_min = 1.0e-4f;
    kalman::Scalar gyro_sigma_max = 1.0e-1f;

    // 零偏随机游走强度 (rad/s, 每拍幅度); 固定值, 不做在线自适应。
    kalman::Scalar bias_walk_sigma = 1.0e-3f;

    // 动态噪声估计的指数平滑系数, (0, 1]
    kalman::Scalar noise_alpha = 0.05f;

    // ---- 静止判定 ----
    // 编码器主证据: |v| <= lin_th 且 |omega_wheel| <= ang_th
    kalman::Scalar stationary_linear_threshold = 0.02f;   // m/s
    kalman::Scalar stationary_angular_threshold = 0.05f;  // rad/s

    // 陀螺一致性: delta = gz - bias_hat
    //   delta^2 <= chi2 * (P_bb + R + allowance^2) 且 |delta| <= abs_bound
    kalman::Scalar stationary_chi2_gate = 6.63f;       // chi2(1, 99%)
    kalman::Scalar stationary_gyro_allowance = 0.01f;  // 零偏漂移容许量 (rad/s)
    kalman::Scalar stationary_abs_gyro_bound = 0.05f;  // 绝对上限 (rad/s)

    // 打滑判据: 陀螺推算角速度与轮速角速度之差超过该值时拒绝判静止 (rad/s)。
    // 轮胎滑移时两者系统性失配，借此避免把"轮子不转但车体在转"误判为静止。
    kalman::Scalar stationary_slip_tolerance = 0.05f;

    // 连续满足以上条件的累计时间超过该值才判静止 (s)
    kalman::Scalar stationary_debounce_time = 0.5f;
    // 已判静止后, 连续不满足条件的累计时间超过该值才退出静止 (s), 防止临界抖动
    kalman::Scalar stationary_exit_debounce_time = 0.1f;

    // 进入静止的第一拍是否允许用交叉协方差顺带修正航向。
    // 修正幅度限制在 stationary_max_theta_correction 以内, 避免瞬间跳变。
    bool stationary_theta_correction = true;
    kalman::Scalar stationary_max_theta_correction = 0.02f;  // rad
};

} // namespace locator::position

#endif
