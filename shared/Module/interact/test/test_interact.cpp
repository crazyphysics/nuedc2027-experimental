/**
 * @file test_interact.cpp
 * @brief interact 胶水层集成测试。
 *
 * 不验证各模块的算法细节（path_tracker/actuator 各有自己的单测），
 * 只验证数据链路：
 *   Inputs（编码器） -> 航迹推算 -> path_tracker -> actuator -> Outputs
 * 使用默认配置；容差 1e-4 用于断言规划器/速度输出的浮点结果。
 */

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "interact/interact.h"

namespace
{

using interact::Config;
using interact::Inputs;
using interact::Interact;

constexpr float kTolerance = 1e-4f;

// (0,0)->(5,0) 的 SinglePass 直线路径，作为跟踪链路的输入
common::Path StraightPath()
{
    common::Path path;
    path.segments = {{{0.0f, 0.0f}, 0.0f}, {{5.0f, 0.0f}, 0.0f}};
    path.repetition = 1;
    path.shape = common::PathShape::SinglePass;
    return path;
}

// 以恒定编码器线速度驱动定位器，让位姿沿路径前进，便于触发“跑完”。
// 本组测试只关心 Interact 的输出行为，不模拟真实车辆动力学。
void TickWithEncoderSpeed(Interact& interact, float speed)
{
    Inputs inputs;
    inputs.encoder.linear = speed;
    interact.SetInputs(inputs);
    interact.Tick(0.01f);
}

}  // namespace

// 默认配置、无输入：输出应为零，位姿有限，且未启动跟踪
TEST(InteractTest, DefaultsAtRest)
{
    Interact interact;
    interact.Tick(0.1f);

    EXPECT_NEAR(interact.GetOutputs().chassis.linear, 0.0f, kTolerance);
    EXPECT_NEAR(interact.GetOutputs().chassis.angular, 0.0f, kTolerance);
    EXPECT_TRUE(std::isfinite(interact.GetPose().px));
    EXPECT_TRUE(std::isfinite(interact.GetPose().py));
    EXPECT_TRUE(std::isfinite(interact.GetPose().yaw));
    EXPECT_FALSE(interact.IsTracking());
}

// 航向来自陀螺：编码器轮速 ω=1.0（模拟滑移）但 gyro_z=0.2 时，2 s 后 yaw 应为 0.4 而不是 2.0
TEST(InteractTest, HeadingFollowsGyroNotWheelSlip)
{
    Interact interact;

    Inputs inputs;
    inputs.encoder.linear = 0.3f;
    inputs.encoder.angular = 1.0f;  // 轮速推算严重偏大
    inputs.gyro_z = 0.2f;           // 车体真实角速度
    interact.SetInputs(inputs);

    for (int i = 0; i < 200; ++i)
    {
        interact.Tick(0.01f);
    }

    EXPECT_NEAR(interact.GetPose().yaw, 0.4f, 1.0e-2f);
}

// 目标速度必须经过执行器斜坡：默认加速度 0.5 m/s²，0.1 s 只应输出 0.05
TEST(InteractTest, TargetSpeedRampsThroughPlanner)
{
    Interact interact;
    interact.SetTargetSpeed(0.5f);
    interact.Tick(0.1f);

    // 默认执行器线加速度 0.5 m/s²，0.1 s 后应为 0.05 m/s
    EXPECT_NEAR(interact.GetOutputs().chassis.linear, 0.05f, 1e-4f);
}

// 编码器持续报告 1 m/s：位姿由精确圆弧积分得到，1 s 后 x 应精确前进 1 m
TEST(InteractTest, EncoderInputMovesPose)
{
    Interact interact;

    Inputs inputs;
    inputs.encoder.linear = 1.0f;
    interact.SetInputs(inputs);

    for (int i = 0; i < 100; ++i)
    {
        interact.Tick(0.01f);
    }

    EXPECT_NEAR(interact.GetPose().px, 1.0f, 1e-3f);
    EXPECT_NEAR(interact.GetPose().py, 0.0f, 1e-3f);
    EXPECT_NEAR(interact.GetPose().yaw, 0.0f, 1e-3f);
}

// 设置路径后第一拍应自动启动跟踪；直线路径上 κ≈0，角速度应保持 0
TEST(InteractTest, PathGlueDrivesTracking)
{
    const common::Path path = StraightPath();
    Interact interact;
    interact.SetTargetSpeed(0.2f);
    interact.SetPath(&path);

    interact.Tick(0.01f);
    ASSERT_TRUE(interact.IsTracking());

    for (int i = 0; i < 200; ++i)
    {
        interact.Tick(0.01f);
    }

    // 直线路径上角速度应保持为零
    EXPECT_NEAR(interact.GetOutputs().chassis.angular, 0.0f, 1e-3f);
    EXPECT_TRUE(std::isfinite(interact.GetOutputs().chassis.linear));
}

// SetPath(nullptr) 后应停止跟踪，下一拍曲率归零
TEST(InteractTest, ClearingPathStopsTracking)
{
    const common::Path path = StraightPath();
    Interact interact;
    interact.SetPath(&path);
    interact.Tick(0.01f);
    ASSERT_TRUE(interact.IsTracking());

    interact.SetPath(nullptr);
    interact.Tick(0.01f);
    EXPECT_FALSE(interact.IsTracking());
    EXPECT_NEAR(interact.GetOutputs().chassis.angular, 0.0f, kTolerance);
}

// 重新 SetPath 会重置启动标志，下一拍应再次进入跟踪
TEST(InteractTest, SettingPathAgainRestartsTracking)
{
    const common::Path path = StraightPath();
    Interact interact;
    interact.SetPath(&path);
    interact.Tick(0.01f);
    ASSERT_TRUE(interact.IsTracking());

    interact.SetPath(&path);
    interact.Tick(0.01f);
    EXPECT_TRUE(interact.IsTracking());
}

// NaN 前视距离应回退为默认 0.5 m，不应破坏跟踪与输出
TEST(InteractTest, InvalidLookaheadFallsBackToDefault)
{
    const common::Path path = StraightPath();

    Config config = Config{};
    config.lookahead_distance = std::numeric_limits<float>::quiet_NaN();

    Interact interact;
    interact.SetConfig(config);
    interact.SetPath(&path);
    interact.Tick(0.01f);

    EXPECT_TRUE(interact.IsTracking());
    EXPECT_TRUE(std::isfinite(interact.GetOutputs().chassis.linear));
    EXPECT_TRUE(std::isfinite(interact.GetOutputs().chassis.angular));
}

// 0 前视距离同样回退，跟踪与输出保持有限
TEST(InteractTest, ZeroLookaheadFallsBackToDefault)
{
    const common::Path path = StraightPath();

    Config config = Config{};
    config.lookahead_distance = 0.0f;

    Interact interact;
    interact.SetConfig(config);
    interact.SetPath(&path);
    interact.Tick(0.01f);

    EXPECT_TRUE(interact.IsTracking());
    EXPECT_TRUE(std::isfinite(interact.GetOutputs().chassis.linear));
}

// 路径跑完后必须停车：完成瞬间目标线速度被清零，
// 执行器按默认减速度 1 m/s² 从 0.5 m/s 在约 0.5 s 内降到 0。
TEST(InteractTest, StopsAfterPathFinished)
{
    common::Path path;
    path.segments = {{{0.0f, 0.0f}, 0.0f}, {{2.0f, 0.0f}, 0.0f}};
    path.repetition = 1;
    path.shape = common::PathShape::SinglePass;

    Interact interact;
    interact.SetTargetSpeed(0.5f);
    interact.SetPath(&path);

    bool finished = false;
    for (int i = 0; i < 2000; ++i)
    {
        TickWithEncoderSpeed(interact, 1.0f);
        if (interact.IsFinished())
        {
            finished = true;
            break;
        }
    }
    ASSERT_TRUE(finished);
    // 完成的那一拍还在运动，随后才按斜坡减速
    EXPECT_GT(interact.GetOutputs().chassis.linear, 0.05f);

    for (int i = 0; i < 100; ++i)
    {
        TickWithEncoderSpeed(interact, 1.0f);
    }
    EXPECT_NEAR(interact.GetOutputs().chassis.linear, 0.0f, 1e-3f);
    EXPECT_NEAR(interact.GetOutputs().chassis.angular, 0.0f, 1e-3f);
}

// 停车后重新设置路径：应恢复之前保存的目标速度并再次起步
TEST(InteractTest, RestartAfterFinishedRestoresTargetSpeed)
{
    common::Path path;
    path.segments = {{{0.0f, 0.0f}, 0.0f}, {{2.0f, 0.0f}, 0.0f}};
    path.repetition = 1;
    path.shape = common::PathShape::SinglePass;

    Interact interact;
    interact.SetTargetSpeed(0.5f);
    interact.SetPath(&path);

    bool finished = false;
    for (int i = 0; i < 2000; ++i)
    {
        TickWithEncoderSpeed(interact, 1.0f);
        if (interact.IsFinished())
        {
            finished = true;
            break;
        }
    }
    ASSERT_TRUE(finished);

    // 先等它按斜坡停住
    for (int i = 0; i < 100; ++i)
    {
        TickWithEncoderSpeed(interact, 1.0f);
    }
    EXPECT_NEAR(interact.GetOutputs().chassis.linear, 0.0f, 1e-3f);

    interact.SetPath(&path);
    TickWithEncoderSpeed(interact, 1.0f);
    EXPECT_TRUE(interact.IsTracking());
    EXPECT_FALSE(interact.IsFinished());

    for (int i = 0; i < 20; ++i)
    {
        TickWithEncoderSpeed(interact, 1.0f);
    }
    // 目标速度 0.5 m/s 被恢复，线速度重新爬升
    EXPECT_GT(interact.GetOutputs().chassis.linear, 0.0f);
}
