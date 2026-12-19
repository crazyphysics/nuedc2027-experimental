/**
* @file locator.cpp
* @author lyh
* @date 2026-10-30
* @brief 两状态航向估计实现
*
* 模型与推导见 kalman.md:
*   x = [theta, gyro_bias]
*   运动: theta += (gz - bias) dt
*   静止: z = gz, H = [0, 1] 观测 bias, 并冻结 theta
*   位置: 用编码器 v 与 KF 航向做航迹积分（不在 KF 状态里）
*/

#include "locator/position/locator.h"

#include <cmath>
#include <limits>

namespace locator::position
{

namespace
{

// 状态向量所有元素必须有限
bool IsFiniteVector(const StateVector& value)
{
    for (int i = 0; i < kStateDim; ++i)
    {
        if (!std::isfinite(value(i)))
        {
            return false;
        }
    }
    return true;
}

// 协方差对角元必须有限且非负
bool IsFiniteNonNegativeVector(const StateVector& value)
{
    for (int i = 0; i < kStateDim; ++i)
    {
        if (!std::isfinite(value(i)) || value(i) < 0)
        {
            return false;
        }
    }
    return true;
}

bool IsFiniteEncoderSample(const sensor::EncoderSample& sample)
{
    return std::isfinite(sample.vx) && std::isfinite(sample.vy) &&
           std::isfinite(sample.omega);
}

bool IsFiniteImuSample(const sensor::ImuSample& sample)
{
    return std::isfinite(sample.ax) && std::isfinite(sample.ay) &&
           std::isfinite(sample.gz);
}

// 零偏观测不使用 NIS 门限: 传最大标量让库总是接受
kalman::Scalar NoGate()
{
    return std::numeric_limits<kalman::Scalar>::max();
}

} // namespace

Locator::Locator(const sensor::Encoder* encoder, const sensor::Imu* imu)
    : encoder_(encoder)
    , imu_(imu)
{
    RefreshHealthBinding();
}

void Locator::SetSources(const sensor::Encoder* encoder, const sensor::Imu* imu)
{
    encoder_ = encoder;
    imu_ = imu;
    RefreshHealthBinding();
}

void Locator::Init(const Config& config)
{
    config_ = config;
    initialized_ = false;
    health_ = Health{};
    RefreshHealthBinding();

    if (!ValidateConfig(config_))
    {
        health_.finite = false;
        return;
    }

    StateCovariance initial_covariance = StateCovariance::Zero();
    for (int i = 0; i < kStateDim; ++i)
    {
        initial_covariance(i, i) = config_.initial_variance(i);
    }
    filter_.Reset(config_.initial_state, initial_covariance);

    px_ = 0.0;
    py_ = 0.0;
    stationary_ = false;
    was_stationary_ = false;
    still_time_ = 0;
    moving_time_ = 0;
    gyro_sigma_ = config_.gyro_sigma;
    gyro_noise_window_.Reset();
    last_bias_nis_ = 0;
    last_vx_ = 0;
    last_omega_ = 0;
    initialized_ = true;
}

void Locator::Reset()
{
    Init(config_);
}

bool Locator::Step(kalman::Scalar dt)
{
    if (!initialized_ || !std::isfinite(dt) || !(dt > 0))
    {
        return false;
    }

    RefreshHealthBinding();
    health_.finite = true;

    // 1. 读编码器（v 用于平移与静止检测；omega 只用于静止检测）
    sensor::EncoderSample encoder_sample{};
    bool encoder_valid = false;
    if (encoder_ != nullptr && encoder_->IsBound())
    {
        if (!encoder_->Read(&encoder_sample))
        {
            ++health_.encoder_read_fail;
        }
        else if (!IsFiniteEncoderSample(encoder_sample))
        {
            ++health_.encoder_invalid;
        }
        else
        {
            encoder_valid = true;
        }
    }

    // 2. 读 IMU（只使用 gz）
    sensor::ImuSample imu_sample{};
    bool imu_valid = false;
    if (imu_ != nullptr && imu_->IsBound())
    {
        if (!imu_->Read(&imu_sample))
        {
            ++health_.imu_read_fail;
        }
        else if (!IsFiniteImuSample(imu_sample))
        {
            ++health_.imu_invalid;
        }
        else
        {
            imu_valid = true;
        }
    }

    // 3. 静止判定
    //    (a) 编码器主证据：轮子不转（打滑时轮速非零，不会误判）
    const bool encoder_still =
        encoder_valid &&
        std::fabs(encoder_sample.vx) <= config_.stationary_linear_threshold &&
        std::fabs(encoder_sample.omega) <= config_.stationary_angular_threshold;

    //    (b) 陀螺一致性：与当前零偏估计的偏差要在零偏不确定度 + 漂移容许量内
    bool gyro_consistent = false;
    bool slip_consistent = false;
    if (imu_valid)
    {
        const kalman::Scalar bias_hat = filter_.State()(kGyroBias);
        const kalman::Scalar p_bb =
            filter_.Covariance()(kGyroBias, kGyroBias);
        const kalman::Scalar s_test =
            p_bb + gyro_sigma_ * gyro_sigma_ +
            config_.stationary_gyro_allowance * config_.stationary_gyro_allowance;
        const kalman::Scalar delta = imu_sample.gz - bias_hat;
        gyro_consistent =
            delta * delta <= config_.stationary_chi2_gate * s_test &&
            std::fabs(delta) <= config_.stationary_abs_gyro_bound;

        //    (c) 打滑判据：陀螺推算角速度与轮速角速度一致才可信
        if (encoder_valid)
        {
            const kalman::Scalar slip =
                std::fabs(delta - encoder_sample.omega);
            slip_consistent =
                slip <= config_.stationary_slip_tolerance;
        }
    }

    const bool still_conditions =
        encoder_still && gyro_consistent && slip_consistent;

    if (!stationary_)
    {
        // 进入静止: 连续满足条件达到去抖时间
        still_time_ = still_conditions ? still_time_ + dt : 0;
        stationary_ =
            still_time_ >= config_.stationary_debounce_time && imu_valid;
        moving_time_ = 0;
    }
    else
    {
        // 退出静止: 连续不满足条件达到退出迟滞时间才退出, 防止临界抖动
        moving_time_ = still_conditions ? 0 : moving_time_ + dt;
        if (moving_time_ >= config_.stationary_exit_debounce_time)
        {
            stationary_ = false;
            still_time_ = 0;
            moving_time_ = 0;
        }
    }
    health_.stationary = stationary_;
    const bool entering_stationary = stationary_ && !was_stationary_;

    const kalman::Scalar theta_previous = filter_.State()(kTheta);

    // 4. 运动/静止两个模式
    if (!stationary_)
    {
        if (imu_valid)
        {
            if (!PredictStep(imu_sample.gz, dt))
            {
                health_.finite = false;
                return false;
            }
            last_omega_ = imu_sample.gz - filter_.State()(kGyroBias);
        }
        else
        {
            // 没有陀螺读数: 保持航向, 位置仍用编码器前进
            last_omega_ = 0;
        }
    }
    else
    {
        // 静止: 不预测（冻结 theta）；用 gz 观测零偏
        if (imu_valid)
        {
            const bool allow_correction =
                entering_stationary && config_.stationary_theta_correction;
            BiasUpdateStep(imu_sample.gz, allow_correction);
            if (allow_correction)
            {
                // 限制进入静止首拍的航向修正幅度, 避免瞬间跳变
                StateVector corrected = filter_.State();
                const kalman::Scalar delta =
                    kalman::WrapPi(corrected(kTheta) - theta_previous);
                const kalman::Scalar max_correction =
                    config_.stationary_max_theta_correction;
                if (std::fabs(delta) > max_correction)
                {
                    corrected(kTheta) =
                        theta_previous +
                        (delta > 0 ? max_correction : -max_correction);
                    filter_.SetState(corrected);
                }
            }
            UpdateGyroNoiseEstimate(imu_sample.gz);
        }
        last_omega_ = 0;
    }

    // 5. 航向归一化
    StateVector state = filter_.State();
    state(kTheta) = kalman::WrapPi(state(kTheta));
    filter_.SetState(state);

    // 6. 平移积分
    const kalman::Scalar v = encoder_valid ? encoder_sample.vx : 0;
    IntegratePosition(dt, v, theta_previous);
    last_vx_ = v;

    was_stationary_ = stationary_;

    health_.finite = health_.finite && kalman::IsFinite(filter_.State()) &&
                     kalman::IsFinite(filter_.Covariance());
    return health_.finite;
}

bool Locator::Step()
{
    return Step(config_.period);
}

void Locator::ApplyInitialGyroBias(kalman::Scalar gyro_bias)
{
    if (!std::isfinite(gyro_bias))
    {
        return;
    }

    config_.initial_state(kGyroBias) = gyro_bias;
    if (initialized_)
    {
        StateVector state = filter_.State();
        state(kGyroBias) = gyro_bias;
        filter_.SetState(state);
    }
}

Output Locator::GetOutput() const
{
    const StateVector& state = filter_.State();
    Output output;
    output.px = static_cast<kalman::Scalar>(px_);
    output.py = static_cast<kalman::Scalar>(py_);
    output.theta = state(kTheta);
    output.vx = last_vx_;
    output.omega = stationary_ ? 0.0f : last_omega_;
    output.gyro_bias = state(kGyroBias);
    output.valid = initialized_ && health_.finite;
    return output;
}

bool Locator::ValidateConfig(const Config& config) const
{
    if (!std::isfinite(config.period) || !(config.period > 0))
    {
        return false;
    }

    if (!IsFiniteVector(config.initial_state) ||
        !IsFiniteNonNegativeVector(config.initial_variance))
    {
        return false;
    }

    if (!std::isfinite(config.gyro_sigma) || !(config.gyro_sigma > 0) ||
        !std::isfinite(config.gyro_sigma_min) || !(config.gyro_sigma_min > 0) ||
        !std::isfinite(config.gyro_sigma_max) ||
        !(config.gyro_sigma_max >= config.gyro_sigma_min))
    {
        return false;
    }

    if (!std::isfinite(config.bias_walk_sigma) || config.bias_walk_sigma < 0)
    {
        return false;
    }

    if (!std::isfinite(config.noise_alpha) || !(config.noise_alpha > 0) ||
        config.noise_alpha > 1)
    {
        return false;
    }

    if (!std::isfinite(config.stationary_linear_threshold) ||
        config.stationary_linear_threshold < 0 ||
        !std::isfinite(config.stationary_angular_threshold) ||
        config.stationary_angular_threshold < 0 ||
        !std::isfinite(config.stationary_chi2_gate) ||
        !(config.stationary_chi2_gate > 0) ||
        !std::isfinite(config.stationary_gyro_allowance) ||
        config.stationary_gyro_allowance < 0 ||
        !std::isfinite(config.stationary_abs_gyro_bound) ||
        !(config.stationary_abs_gyro_bound > 0) ||
        !std::isfinite(config.stationary_slip_tolerance) ||
        config.stationary_slip_tolerance < 0 ||
        !std::isfinite(config.stationary_debounce_time) ||
        config.stationary_debounce_time < 0 ||
        !std::isfinite(config.stationary_exit_debounce_time) ||
        config.stationary_exit_debounce_time < 0 ||
        !std::isfinite(config.stationary_max_theta_correction) ||
        config.stationary_max_theta_correction < 0)
    {
        return false;
    }

    return true;
}

Locator::StateCovariance Locator::MakeProcessNoise(kalman::Scalar gyro_sigma,
                                                   kalman::Scalar dt) const
{
    const kalman::Scalar gyro_step = gyro_sigma * dt;
    const kalman::Scalar bias_step = config_.bias_walk_sigma * dt;

    StateCovariance q = StateCovariance::Zero();
    q(kTheta, kTheta) = gyro_step * gyro_step;
    q(kGyroBias, kGyroBias) = bias_step * bias_step;
    return q;
}

bool Locator::PredictStep(kalman::Scalar gyro_z, kalman::Scalar dt)
{
    const MotionModel::Input input{gyro_z};
    return filter_.Predict(input, dt, MakeProcessNoise(gyro_sigma_, dt));
}

void Locator::BiasUpdateStep(kalman::Scalar gyro_z, bool allow_theta_correction)
{
    // 静止时真实角速度为 0: z = gz = bias + noise
    //
    // 刚进入静止的第一次更新保留 P_theta_b, 让“发现零偏比估计的大/小”顺带修正
    // 检测窗口内零偏累积的航向误差; 之后的更新把那部分交叉协方差清零,
    // 只更新零偏, 否则静止时陀螺噪声会通过 P_theta_b 让 yaw 持续随机游走
    // (实测约 0.1°/s)。这是一个明确的建模选择。
    if (!allow_theta_correction)
    {
        StateCovariance covariance = filter_.Covariance();
        covariance(kTheta, kGyroBias) = 0;
        covariance(kGyroBias, kTheta) = 0;
        filter_.Reset(filter_.State(), covariance);
    }

    kalman::Vector<1> measurement;
    measurement << gyro_z;

    kalman::Matrix<1, kStateDim> observation = kalman::Matrix<1, kStateDim>::Zero();
    observation(0, kGyroBias) = 1;

    kalman::SquareMatrix<1> noise = kalman::SquareMatrix<1>::Zero();
    noise(0, 0) = gyro_sigma_ * gyro_sigma_;

    // 普通 KF 更新, 不设 NIS 门限
    const kalman::UpdateResult<1> result =
        filter_.Update(measurement, observation, noise, NoGate());
    last_bias_nis_ = result.nis;
    ++health_.bias_updates;

    if (result.status == kalman::UpdateResult<1>::Status::kNumericalError)
    {
        health_.finite = false;
    }
}

void Locator::UpdateGyroNoiseEstimate(kalman::Scalar gyro_z)
{
    kalman::Vector<1> sample;
    sample << gyro_z;
    gyro_noise_window_.Push(sample);

    if (gyro_noise_window_.Size() < kNoiseMinSamples)
    {
        return;
    }

    const kalman::Scalar variance = gyro_noise_window_.Variance()(0);
    const kalman::Scalar smoothed =
        (1.0f - config_.noise_alpha) * gyro_sigma_ * gyro_sigma_ +
        config_.noise_alpha * variance;

    const kalman::Scalar min_sq = config_.gyro_sigma_min * config_.gyro_sigma_min;
    const kalman::Scalar max_sq = config_.gyro_sigma_max * config_.gyro_sigma_max;
    kalman::Scalar clamped = smoothed;
    if (clamped < min_sq)
    {
        clamped = min_sq;
    }
    if (clamped > max_sq)
    {
        clamped = max_sq;
    }
    gyro_sigma_ = std::sqrt(clamped);
}

void Locator::IntegratePosition(kalman::Scalar dt, kalman::Scalar v,
                                kalman::Scalar theta_previous)
{
    if (!std::isfinite(v))
    {
        v = 0;
    }

    const kalman::Scalar theta_now = filter_.State()(kTheta);
    const double delta_theta =
        static_cast<double>(kalman::WrapPi(theta_now - theta_previous));
    const double theta_mid =
        static_cast<double>(theta_previous) + 0.5 * delta_theta;

    px_ += static_cast<double>(v) * std::cos(theta_mid) * static_cast<double>(dt);
    py_ += static_cast<double>(v) * std::sin(theta_mid) * static_cast<double>(dt);
}

void Locator::RefreshHealthBinding()
{
    health_.encoder_bound = encoder_ != nullptr && encoder_->IsBound();
    health_.imu_bound = imu_ != nullptr && imu_->IsBound();
}

} // namespace locator::position
