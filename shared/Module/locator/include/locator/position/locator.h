/**
* @file locator.h
* @author lyh
* @date 2026-10-30
* @brief 平面定位器: 两状态 KF（航向 + 陀螺零偏）
*
* 核心思想:
*   - 陀螺 gz 作为预测输入积分航向（不受轮胎滑移影响）;
*   - 编码器纵向速度负责平移积分（不把轮速 omega 当航向观测）;
*   - 静止时真实角速度为 0, 用 gz 观测零偏, 并冻结航向。
*
* 两个工作模式（运动 M / 静止 S）构成一个两模式线性高斯模型,
* 数学推导见 kalman.md。
*
* 使用方式:
*   1. 创建 sensor::Encoder / sensor::Imu 并 Bind 读取回调;
*   2. 构造 Locator 并调用 Init(Config);
*   3. 以固定周期调用 Step(dt) 或 Step();
*   4. 通过 GetOutput() / GetState() 读取位姿。
*
* 不拥有传感器对象, 不分配内存, 不依赖具体硬件。
*/

#ifndef LOCATOR_POSITION_LOCATOR_H_
#define LOCATOR_POSITION_LOCATOR_H_

#include "kalman.h"
#include "locator/position/config.h"
#include "locator/position/motion_model.h"
#include "locator/position/types.h"
#include "locator/sensor/encoder.h"
#include "locator/sensor/imu.h"

namespace locator::position
{

/**
 * @brief 两状态平面定位器
 *
 * 运动模式: theta' = theta + (gz - b) dt, P' = A P A^T + Q
 * 静止模式: 冻结 theta, 用 z = gz, H = [0, 1] 观测零偏
 *
 * 位置 (px, py) 在 KF 之外用编码器 v 与 KF 航向积分。
 */
class Locator
{
public:
    // 静止窗口内陀螺噪声估计的滑窗长度与最少样本数（编译期固定, 无堆分配）
    static constexpr int kNoiseWindow = 100;
    static constexpr int kNoiseMinSamples = 10;

    Locator() = default;

    /**
     * @brief 构造并设置传感器来源; 可传 nullptr 表示不使用
     */
    explicit Locator(const sensor::Encoder* encoder,
                     const sensor::Imu* imu = nullptr);

    /**
     * @brief 设置传感器来源, 传 nullptr 表示不使用该传感器
     */
    void SetSources(const sensor::Encoder* encoder, const sensor::Imu* imu);

    /**
     * @brief 校验配置并初始化滤波器; 配置非法时保持未初始化状态
     */
    void Init(const Config& config);

    /**
     * @brief 用当前配置重新初始化（位置清零）
     */
    void Reset();

    /**
     * @brief 执行一拍预测/更新 + 平移积分
     *
     * @return 本拍数值有效时返回 true; 未初始化、dt 非法或出现非有限值时返回 false
     */
    bool Step(kalman::Scalar dt);

    /**
     * @brief 使用配置中的标称周期执行一拍
     */
    bool Step();

    /**
     * @brief 在运行前/运行中设置陀螺仪初始零偏
     *
     * 通常先用 Calibrator 在静止状态下求均值, 再写入这里。
     * 同时更新 config_.initial_state, 因此 Reset() 后仍然生效。
     */
    void ApplyInitialGyroBias(kalman::Scalar gyro_bias);

    /**
     * @brief 当前二维状态向量 [theta, gyro_bias]
     */
    const StateVector& GetState() const { return filter_.State(); }

    /**
     * @brief 按字段展开的定位输出
     */
    Output GetOutput() const;
    const Health& GetHealth() const { return health_; }
    const Config& GetConfig() const { return config_; }
    bool IsInitialized() const { return initialized_; }

    // 诊断: 最近一次静止零偏观测的 NIS（观测本身不加门限）
    kalman::Scalar GetLastBiasNis() const { return last_bias_nis_; }

    // 诊断: 当前使用的陀螺噪声标准差估计（静止窗口内动态更新）
    kalman::Scalar GetEstimatedGyroSigma() const { return gyro_sigma_; }

private:
    using Filter = kalman::ExtendedKalmanFilter<kStateDim, MotionModel>;
    using StateCovariance = kalman::SquareMatrix<kStateDim>;

    bool ValidateConfig(const Config& config) const;

    // Q = diag((gyro_sigma*dt)^2, (bias_walk_sigma*dt)^2)
    StateCovariance MakeProcessNoise(kalman::Scalar gyro_sigma,
                                     kalman::Scalar dt) const;

    // 运动模式的一拍预测
    bool PredictStep(kalman::Scalar gyro_z, kalman::Scalar dt);

    // 静止模式的一拍零偏观测（普通 KF 更新, 不设 NIS 门限）
    // allow_theta_correction: 仅刚进入静止的第一次更新允许通过 P_theta_b 修正航向,
    // 用来抵扣检测窗口内零偏累积的航向误差; 之后冻结航向, 避免噪声随机游走。
    void BiasUpdateStep(kalman::Scalar gyro_z, bool allow_theta_correction);

    // 用滑窗方差更新陀螺噪声估计（只在静止拍调用）
    void UpdateGyroNoiseEstimate(kalman::Scalar gyro_z);

    // 用编码器 v 与前后航向中点积分位置
    void IntegratePosition(kalman::Scalar dt, kalman::Scalar v,
                           kalman::Scalar theta_previous);

    void RefreshHealthBinding();

    // 传感器来源: 不拥有对象, 只保存指针
    const sensor::Encoder* encoder_ = nullptr;
    const sensor::Imu* imu_ = nullptr;

    Config config_{};
    Filter filter_{};          // 二维 KF
    Health health_{};
    bool initialized_ = false;

    // 平移状态（KF 之外）
    double px_ = 0.0;
    double py_ = 0.0;

    // 静止检测与噪声估计
    bool stationary_ = false;
    bool was_stationary_ = false;  // 上一拍是否静止, 用于识别“刚进入静止”
    kalman::Scalar still_time_ = 0;
    kalman::Scalar moving_time_ = 0;  // 静止后连续不满足静止条件的累计时间 (退出迟滞)
    kalman::Scalar gyro_sigma_ = 0.01f;  // 当前使用的陀螺噪声标准差
    kalman::SlidingWindowVariance<1, kNoiseWindow> gyro_noise_window_{};

    // 最近一拍的诊断量
    kalman::Scalar last_bias_nis_ = 0;
    kalman::Scalar last_vx_ = 0;
    kalman::Scalar last_omega_ = 0;
};

} // namespace locator::position

#endif // LOCATOR_POSITION_LOCATOR_H_
