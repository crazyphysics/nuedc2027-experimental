/**
* @file test_ekf.cpp
* @author lyh
* @date 2026-10-30
* @brief 两状态航向估计器端到端测试
*
* 使用确定性的“真实系统”注入编码器与陀螺样本，验证：
*   - 运动时航向来自陀螺，不受轮速滑移影响；
*   - 静止时冻结航向、在线估计零偏；
*   - 静止判定依赖编码器 + 陀螺一致性；
*   - 动态噪声估计、角度归一化、配置校验等。
*/

#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "locator/position/locator.h"

namespace
{

constexpr kalman::Scalar kPi = 3.14159265358979323846f;

/// 确定性“真实系统”
struct Plant
{
    float v = 0.0f;             // 编码器纵向速度 (m/s)
    float omega_wheel = 0.0f;   // 编码器轮速角速度 (可能因滑移偏离真实值)
    float true_omega = 0.0f;    // 车体真实角速度 (rad/s)
    float gyro_bias = 0.0f;     // 陀螺零偏 (rad/s)

    bool encoder_ok = true;
    bool imu_ok = true;

    // 陀螺噪声：0 表示无噪声；非零时交替 ±amp（方差 = amp^2）
    float gyro_noise_amp = 0.0f;
    int noise_tick = 0;
};

bool ReadEncoder(void* context, locator::sensor::EncoderSample* sample)
{
    auto* plant = static_cast<Plant*>(context);
    if (plant == nullptr || sample == nullptr || !plant->encoder_ok)
    {
        return false;
    }
    sample->vx = plant->v;
    sample->vy = 0.0f;
    sample->omega = plant->omega_wheel;
    return true;
}

bool ReadImu(void* context, locator::sensor::ImuSample* sample)
{
    auto* plant = static_cast<Plant*>(context);
    if (plant == nullptr || sample == nullptr || !plant->imu_ok)
    {
        return false;
    }
    float noise = 0.0f;
    if (plant->gyro_noise_amp != 0.0f)
    {
        noise = ((plant->noise_tick++ & 1) != 0) ? plant->gyro_noise_amp
                                                 : -plant->gyro_noise_amp;
    }
    sample->ax = 0.0f;
    sample->ay = 0.0f;
    sample->gz = plant->true_omega + plant->gyro_bias + noise;
    return true;
}

using Locator = locator::position::Locator;
using Config = locator::position::Config;

Config MakeConfig(kalman::Scalar dt)
{
    Config config;
    config.period = dt;
    return config;
}

void RunSteps(Locator* locator, Plant* plant, float dt, int steps)
{
    // 测试里的 Plant 状态按阶段手动设置，这里不推进它
    (void)plant;
    for (int i = 0; i < steps; ++i)
    {
        locator->Step(dt);
    }
}

} // namespace

TEST(Locator, InitProducesValidZeroOutput)
{
    Plant plant;
    locator::sensor::Encoder encoder;
    locator::sensor::Imu imu;
    encoder.Bind(&ReadEncoder, &plant);
    imu.Bind(&ReadImu, &plant);

    Locator locator(&encoder, &imu);
    locator.Init(MakeConfig(0.01f));

    ASSERT_TRUE(locator.IsInitialized());
    ASSERT_TRUE(locator.Step(0.01f));

    const locator::position::Output output = locator.GetOutput();
    EXPECT_TRUE(output.valid);
    EXPECT_NEAR(output.px, 0.0f, 1.0e-6f);
    EXPECT_NEAR(output.py, 0.0f, 1.0e-6f);
    EXPECT_NEAR(output.theta, 0.0f, 1.0e-6f);
    EXPECT_NEAR(output.gyro_bias, 0.0f, 1.0e-6f);
}

TEST(Locator, StaticGyroBiasConverges)
{
    // 静止、陀螺带 0.01 rad/s 零偏：静止判定成立后在线估计零偏
    Plant plant;
    plant.gyro_bias = 0.01f;

    locator::sensor::Encoder encoder;
    locator::sensor::Imu imu;
    encoder.Bind(&ReadEncoder, &plant);
    imu.Bind(&ReadImu, &plant);
    Locator locator(&encoder, &imu);
    locator.Init(MakeConfig(0.01f));

    RunSteps(&locator, &plant, 0.01f, 500);

    const locator::position::Output output = locator.GetOutput();
    const locator::position::Health& health = locator.GetHealth();
    EXPECT_TRUE(health.stationary);
    EXPECT_GT(health.bias_updates, 0u);
    EXPECT_NEAR(output.gyro_bias, 0.01f, 2.0e-3f);
    EXPECT_NEAR(output.theta, 0.0f, 2.0e-3f);
    EXPECT_LT(std::fabs(output.px), 1.0e-3f);
}

TEST(Locator, StationaryFreezesYaw)
{
    // 先转弯建立航向，再停车；静止后航向不应继续漂
    Plant plant;
    plant.v = 0.1f;
    plant.true_omega = 1.0f;
    plant.omega_wheel = 1.0f;

    locator::sensor::Encoder encoder;
    locator::sensor::Imu imu;
    encoder.Bind(&ReadEncoder, &plant);
    imu.Bind(&ReadImu, &plant);
    Locator locator(&encoder, &imu);
    locator.Init(MakeConfig(0.01f));

    RunSteps(&locator, &plant, 0.01f, 100);  // 1 s 转弯
    const float theta_after_turn = locator.GetOutput().theta;
    EXPECT_NEAR(theta_after_turn, 1.0f, 0.05f);

    // 停车，并给陀螺一个残余零偏，考验静止段的零偏更新
    plant.v = 0.0f;
    plant.true_omega = 0.0f;
    plant.omega_wheel = 0.0f;
    plant.gyro_bias = 0.05f;

    RunSteps(&locator, &plant, 0.01f, 200);  // 2 s，进入静止并收敛
    ASSERT_TRUE(locator.GetHealth().stationary);
    const float theta_1 = locator.GetOutput().theta;

    RunSteps(&locator, &plant, 0.01f, 300);  // 再 3 s
    const float theta_2 = locator.GetOutput().theta;

    // 静止段航向应保持不漂（允许零偏更新带来的一次性小修正）
    EXPECT_NEAR(theta_2, theta_1, 2.0e-3f);
    EXPECT_NEAR(locator.GetOutput().gyro_bias, 0.05f, 2.0e-3f);
}

TEST(Locator, StationaryYawStaysExactlyConstant)
{
    // 静止 + 陀螺噪声：零偏观测不应把噪声积分进航向
    Plant plant;
    plant.gyro_noise_amp = 0.02f;

    locator::sensor::Encoder encoder;
    locator::sensor::Imu imu;
    encoder.Bind(&ReadEncoder, &plant);
    imu.Bind(&ReadImu, &plant);
    Locator locator(&encoder, &imu);
    locator.Init(MakeConfig(0.01f));

    RunSteps(&locator, &plant, 0.01f, 300);  // 3 s，进入静止并稳定
    ASSERT_TRUE(locator.GetHealth().stationary);
    const float theta_1 = locator.GetOutput().theta;

    RunSteps(&locator, &plant, 0.01f, 500);  // 再 5 s
    const float theta_2 = locator.GetOutput().theta;

    EXPECT_NEAR(theta_2, theta_1, 1.0e-6f);
}

TEST(Locator, GyroHeadingIgnoresEncoderOmega)
{
    // 轮速因滑移报告 1.0 rad/s，但车体真实角速度是 0.2：航向必须按 0.2 转
    Plant plant;
    plant.v = 0.3f;
    plant.true_omega = 0.2f;
    plant.omega_wheel = 1.0f;

    locator::sensor::Encoder encoder;
    locator::sensor::Imu imu;
    encoder.Bind(&ReadEncoder, &plant);
    imu.Bind(&ReadImu, &plant);
    Locator locator(&encoder, &imu);
    locator.Init(MakeConfig(0.01f));

    RunSteps(&locator, &plant, 0.01f, 200);  // 2 s

    const locator::position::Output output = locator.GetOutput();
    EXPECT_NEAR(output.theta, 0.4f, 1.0e-2f);  // 2 s * 0.2 rad/s
    EXPECT_NEAR(output.omega, 0.2f, 1.0e-2f);
    EXPECT_FALSE(locator.GetHealth().stationary);
}

TEST(Locator, TranslationUsesEncoderVelocity)
{
    Plant plant;
    plant.v = 0.5f;
    plant.true_omega = 0.0f;
    plant.omega_wheel = 0.0f;

    locator::sensor::Encoder encoder;
    locator::sensor::Imu imu;
    encoder.Bind(&ReadEncoder, &plant);
    imu.Bind(&ReadImu, &plant);
    Locator locator(&encoder, &imu);
    locator.Init(MakeConfig(0.01f));

    RunSteps(&locator, &plant, 0.01f, 200);  // 2 s

    const locator::position::Output output = locator.GetOutput();
    EXPECT_NEAR(output.px, 1.0f, 2.0e-2f);
    EXPECT_NEAR(output.py, 0.0f, 1.0e-3f);
    EXPECT_NEAR(output.theta, 0.0f, 1.0e-3f);
}

TEST(Locator, WheelSlipInPlaceIsNotStationary)
{
    // 轮子原地打转（滑移）、车体不转：不能判静止，也不能更新零偏
    Plant plant;
    plant.v = 0.0f;
    plant.true_omega = 0.0f;
    plant.omega_wheel = 0.5f;

    locator::sensor::Encoder encoder;
    locator::sensor::Imu imu;
    encoder.Bind(&ReadEncoder, &plant);
    imu.Bind(&ReadImu, &plant);
    Locator locator(&encoder, &imu);
    locator.Init(MakeConfig(0.01f));

    RunSteps(&locator, &plant, 0.01f, 200);

    EXPECT_FALSE(locator.GetHealth().stationary);
    EXPECT_EQ(locator.GetHealth().bias_updates, 0u);
    EXPECT_NEAR(locator.GetOutput().theta, 0.0f, 1.0e-3f);
}

TEST(Locator, GyroRotationWithStoppedWheelsIsNotStationary)
{
    // 编码器说轮子停了，但陀螺显示车体在转：不能判静止
    Plant plant;
    plant.v = 0.0f;
    plant.omega_wheel = 0.0f;
    plant.true_omega = 0.5f;

    locator::sensor::Encoder encoder;
    locator::sensor::Imu imu;
    encoder.Bind(&ReadEncoder, &plant);
    imu.Bind(&ReadImu, &plant);
    Locator locator(&encoder, &imu);
    locator.Init(MakeConfig(0.01f));

    RunSteps(&locator, &plant, 0.01f, 200);  // 2 s

    EXPECT_FALSE(locator.GetHealth().stationary);
    EXPECT_NEAR(locator.GetOutput().theta, 1.0f, 1.0e-2f);
}

TEST(Locator, DynamicGyroNoiseEstimate)
{
    // 静止窗口内注入 ±0.02 的交替噪声，方差应接近 4e-4（σ≈0.02）
    Plant plant;
    plant.gyro_noise_amp = 0.02f;

    locator::sensor::Encoder encoder;
    locator::sensor::Imu imu;
    encoder.Bind(&ReadEncoder, &plant);
    imu.Bind(&ReadImu, &plant);
    Locator locator(&encoder, &imu);
    locator.Init(MakeConfig(0.01f));

    RunSteps(&locator, &plant, 0.01f, 1000);  // 10 s

    const kalman::Scalar estimate = locator.GetEstimatedGyroSigma();
    EXPECT_GT(estimate, 0.015f);
    EXPECT_LT(estimate, 0.025f);
}

TEST(Locator, StationaryDetectionWithOffsetBiasEstimate)
{
    // 零偏估计初始偏 0.03（真值 0.03、初值 0）：仍应检测到静止并收敛
    Plant plant;
    plant.gyro_bias = 0.03f;

    locator::sensor::Encoder encoder;
    locator::sensor::Imu imu;
    encoder.Bind(&ReadEncoder, &plant);
    imu.Bind(&ReadImu, &plant);
    Locator locator(&encoder, &imu);
    locator.Init(MakeConfig(0.01f));

    RunSteps(&locator, &plant, 0.01f, 500);

    EXPECT_TRUE(locator.GetHealth().stationary);
    EXPECT_NEAR(locator.GetOutput().gyro_bias, 0.03f, 2.0e-3f);
}

TEST(Locator, EncoderFailureKeepsGyroHeading)
{
    Plant plant;
    plant.encoder_ok = false;
    plant.true_omega = 0.5f;

    locator::sensor::Encoder encoder;
    locator::sensor::Imu imu;
    encoder.Bind(&ReadEncoder, &plant);
    imu.Bind(&ReadImu, &plant);
    Locator locator(&encoder, &imu);
    locator.Init(MakeConfig(0.01f));

    RunSteps(&locator, &plant, 0.01f, 100);  // 1 s

    EXPECT_GT(locator.GetHealth().encoder_read_fail, 0u);
    EXPECT_FALSE(locator.GetHealth().stationary);
    EXPECT_NEAR(locator.GetOutput().theta, 0.5f, 1.0e-2f);
    EXPECT_NEAR(locator.GetOutput().px, 0.0f, 1.0e-6f);
}

TEST(Locator, ImuFailureHoldsHeadingAndKeepsTranslation)
{
    Plant plant;
    plant.imu_ok = false;
    plant.v = 0.5f;

    locator::sensor::Encoder encoder;
    locator::sensor::Imu imu;
    encoder.Bind(&ReadEncoder, &plant);
    imu.Bind(&ReadImu, &plant);
    Locator locator(&encoder, &imu);
    locator.Init(MakeConfig(0.01f));

    RunSteps(&locator, &plant, 0.01f, 100);  // 1 s

    EXPECT_GT(locator.GetHealth().imu_read_fail, 0u);
    EXPECT_NEAR(locator.GetOutput().theta, 0.0f, 1.0e-6f);
    EXPECT_NEAR(locator.GetOutput().px, 0.5f, 1.0e-2f);
}

TEST(Locator, HeadingWrapsToPi)
{
    Plant plant;
    plant.v = 0.1f;
    plant.true_omega = 2.0f;
    plant.omega_wheel = 2.0f;

    locator::sensor::Encoder encoder;
    locator::sensor::Imu imu;
    encoder.Bind(&ReadEncoder, &plant);
    imu.Bind(&ReadImu, &plant);
    Locator locator(&encoder, &imu);
    locator.Init(MakeConfig(0.01f));

    RunSteps(&locator, &plant, 0.01f, 200);  // 累计 4 rad > pi

    const float theta = locator.GetOutput().theta;
    EXPECT_GE(theta, -kPi);
    EXPECT_LT(theta, kPi);
    EXPECT_LT(std::fabs(std::remainder(theta - 4.0f, 2.0f * kPi)), 0.05f);
}

TEST(Locator, ApplyInitialGyroBiasSetsStateAndSurvivesReset)
{
    Plant plant;
    locator::sensor::Encoder encoder;
    locator::sensor::Imu imu;
    encoder.Bind(&ReadEncoder, &plant);
    imu.Bind(&ReadImu, &plant);
    Locator locator(&encoder, &imu);
    locator.Init(MakeConfig(0.01f));

    locator.ApplyInitialGyroBias(0.03f);
    EXPECT_NEAR(locator.GetState()(locator::position::kGyroBias), 0.03f, 1.0e-6f);

    locator.Reset();
    EXPECT_NEAR(locator.GetState()(locator::position::kGyroBias), 0.03f, 1.0e-6f);
}

TEST(Locator, RejectsInvalidConfig)
{
    Plant plant;
    locator::sensor::Encoder encoder;
    locator::sensor::Imu imu;
    encoder.Bind(&ReadEncoder, &plant);
    imu.Bind(&ReadImu, &plant);

    const float nan = std::numeric_limits<float>::quiet_NaN();

    auto expect_rejected = [&](const Config& config) {
        Locator locator(&encoder, &imu);
        locator.Init(config);
        EXPECT_FALSE(locator.IsInitialized());
        EXPECT_FALSE(locator.Step());
    };

    {
        Config config = MakeConfig(0.0f);
        expect_rejected(config);
    }
    {
        Config config = MakeConfig(0.01f);
        config.period = -1.0f;
        expect_rejected(config);
    }
    {
        Config config = MakeConfig(0.01f);
        config.initial_state(locator::position::kTheta) = nan;
        expect_rejected(config);
    }
    {
        Config config = MakeConfig(0.01f);
        config.initial_variance(locator::position::kTheta) = -1.0f;
        expect_rejected(config);
    }
    {
        Config config = MakeConfig(0.01f);
        config.gyro_sigma = 0.0f;
        expect_rejected(config);
    }
    {
        Config config = MakeConfig(0.01f);
        config.gyro_sigma_min = 0.2f;
        config.gyro_sigma_max = 0.1f;
        expect_rejected(config);
    }
    {
        Config config = MakeConfig(0.01f);
        config.bias_walk_sigma = -1.0f;
        expect_rejected(config);
    }
    {
        Config config = MakeConfig(0.01f);
        config.noise_alpha = 0.0f;
        expect_rejected(config);
    }
    {
        Config config = MakeConfig(0.01f);
        config.noise_alpha = 1.5f;
        expect_rejected(config);
    }
    {
        Config config = MakeConfig(0.01f);
        config.stationary_linear_threshold = -0.1f;
        expect_rejected(config);
    }
    {
        Config config = MakeConfig(0.01f);
        config.stationary_chi2_gate = 0.0f;
        expect_rejected(config);
    }
    {
        Config config = MakeConfig(0.01f);
        config.stationary_gyro_allowance = -0.1f;
        expect_rejected(config);
    }
    {
        Config config = MakeConfig(0.01f);
        config.stationary_abs_gyro_bound = 0.0f;
        expect_rejected(config);
    }
    {
        Config config = MakeConfig(0.01f);
        config.stationary_debounce_time = -0.1f;
        expect_rejected(config);
    }
}

TEST(Locator, RejectsInvalidStepPeriod)
{
    Plant plant;
    locator::sensor::Encoder encoder;
    locator::sensor::Imu imu;
    encoder.Bind(&ReadEncoder, &plant);
    imu.Bind(&ReadImu, &plant);
    Locator locator(&encoder, &imu);
    locator.Init(MakeConfig(0.01f));

    EXPECT_FALSE(locator.Step(0.0f));
    EXPECT_FALSE(locator.Step(-0.001f));
    EXPECT_FALSE(locator.Step(std::numeric_limits<float>::quiet_NaN()));
}
