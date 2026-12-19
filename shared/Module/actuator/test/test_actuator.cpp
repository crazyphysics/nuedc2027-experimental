/**
* @file test_actuator.cpp
* @brief Actuator 单元测试：差速 ω = v·κ、角速度限幅/斜坡与输入消毒。
*
* 线速度斜坡本身由 test_speed_planner 覆盖，这里只验证执行器把
* κ 与规划后的 v 组合成 {linear, angular} 的行为。容差 1e-5。
*/

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "actuator/actuator.h"

namespace
{

using actuator::Actuator;
using actuator::Limits;
using actuator::Targets;

constexpr float kTolerance = 1e-5f;

// 构造全部限值；min_speed 固定 0
Limits MakeLimits(float max_speed, float accel, float decel, float max_omega, float omega_accel)
{
    Limits limits;
    limits.min_speed = 0.0f;
    limits.max_speed = max_speed;
    limits.max_acceleration = accel;
    limits.max_deceleration = decel;
    limits.max_omega = max_omega;
    limits.max_omega_acceleration = omega_accel;
    return limits;
}

}  // namespace

// 默认构造、无目标：输出 {0,0}
TEST(ActuatorTest, DefaultsAtRest)
{
    Actuator actuator;
    const Targets targets = actuator.Update(0.1f);
    EXPECT_NEAR(targets.linear, 0.0f, kTolerance);
    EXPECT_NEAR(targets.angular, 0.0f, kTolerance);
}

// κ=0：只有线速度按斜坡上升（0.5 × 0.1 = 0.05），角速度保持 0
TEST(ActuatorTest, StraightLineRampsLinearOnly)
{
    Actuator actuator(MakeLimits(1.0f, 0.5f, 1.0f, 1.0f, 2.0f));
    actuator.SetCurvature(0.0f);
    actuator.SetTargetSpeed(1.0f);

    const Targets targets = actuator.Update(0.1f);
    EXPECT_NEAR(targets.linear, 0.05f, kTolerance);
    EXPECT_NEAR(targets.angular, 0.0f, kTolerance);
}

// 恒定 κ=1、v 到 0.5 后 ω = v·κ = 0.5（未触发 max_omega）
TEST(ActuatorTest, AngularFollowsSpeedTimesCurvature)
{
    Actuator actuator(MakeLimits(0.5f, 1.0f, 1.0f, 1.0f, 10.0f));
    actuator.SetCurvature(1.0f);
    actuator.SetTargetSpeed(0.5f);
    for (int i = 0; i < 20; ++i)
    {
        actuator.Update(0.1f);
    }

    const Targets targets = actuator.current();
    EXPECT_NEAR(targets.linear, 0.5f, kTolerance);
    EXPECT_NEAR(targets.angular, 0.5f, kTolerance);
}

// 大 κ 时 ω 目标 = 0.5×10 = 5，应先夹到 max_omega=1 再输出
TEST(ActuatorTest, ClampsAngularVelocity)
{
    Actuator actuator(MakeLimits(0.5f, 10.0f, 10.0f, 1.0f, 100.0f));
    actuator.SetCurvature(10.0f);  // ω 目标 = 5 rad/s，应被夹到 1
    actuator.SetTargetSpeed(0.5f);
    for (int i = 0; i < 20; ++i)
    {
        actuator.Update(0.1f);
    }

    EXPECT_NEAR(actuator.current().linear, 0.5f, kTolerance);
    EXPECT_NEAR(actuator.current().angular, 1.0f, kTolerance);
}

// 角速度同样按 max_omega_acceleration 斜坡，不允许单拍跳到目标
TEST(ActuatorTest, AngularRampsByAccelerationLimit)
{
    Actuator actuator(MakeLimits(0.5f, 10.0f, 10.0f, 1.0f, 2.0f));
    actuator.SetCurvature(10.0f);
    actuator.SetTargetSpeed(0.5f);

    // 第一拍线速度直接到 0.5，ω 目标 1.0，但角加速度 2 rad/s² × 0.1 s = 0.2
    EXPECT_NEAR(actuator.Update(0.1f).angular, 0.2f, kTolerance);
    EXPECT_NEAR(actuator.Update(0.1f).angular, 0.4f, kTolerance);
}

// NaN κ 视为直行：已有角速度应平滑回 0，输出始终有限
TEST(ActuatorTest, NonFiniteCurvatureTreatedAsStraight)
{
    Actuator actuator(MakeLimits(0.5f, 10.0f, 10.0f, 1.0f, 10.0f));
    actuator.SetCurvature(1.0f);
    actuator.SetTargetSpeed(0.5f);
    for (int i = 0; i < 10; ++i)
    {
        actuator.Update(0.1f);
    }
    EXPECT_NEAR(actuator.current().angular, 0.5f, kTolerance);

    actuator.SetCurvature(std::numeric_limits<float>::quiet_NaN());
    for (int i = 0; i < 10; ++i)
    {
        actuator.Update(0.1f);
    }
    const Targets targets = actuator.current();
    EXPECT_NEAR(targets.angular, 0.0f, kTolerance);
    EXPECT_TRUE(std::isfinite(targets.linear));
    EXPECT_TRUE(std::isfinite(targets.angular));
}

// dt 非法时不得改变任何输出（线速度与角速度都保持上一拍）
TEST(ActuatorTest, InvalidDtKeepsOutputs)
{
    Actuator actuator(MakeLimits(1.0f, 1.0f, 1.0f, 1.0f, 1.0f));
    actuator.SetCurvature(1.0f);
    actuator.SetTargetSpeed(1.0f);
    actuator.Update(0.1f);
    const Targets before = actuator.current();

    EXPECT_NEAR(actuator.Update(0.0f).linear, before.linear, kTolerance);
    EXPECT_NEAR(actuator.Update(0.0f).angular, before.angular, kTolerance);
    EXPECT_NEAR(actuator.Update(-0.1f).linear, before.linear, kTolerance);
    EXPECT_NEAR(actuator.Update(std::numeric_limits<float>::quiet_NaN()).angular, before.angular,
                kTolerance);
    EXPECT_NEAR(actuator.Update(std::numeric_limits<float>::infinity()).linear, before.linear,
                kTolerance);
}

// ω 限值消毒：NaN 保留默认 1.0，负角加速度按 0 -> 角速度无法变化
TEST(ActuatorTest, SanitizesInvalidOmegaLimits)
{
    Actuator actuator;
    Limits limits = MakeLimits(1.0f, 1.0f, 1.0f, 1.0f, 1.0f);
    limits.max_omega = std::numeric_limits<float>::quiet_NaN();  // 保留默认 1.0
    limits.max_omega_acceleration = -5.0f;                       // 按 0
    actuator.SetLimits(limits);

    actuator.SetCurvature(10.0f);
    actuator.SetTargetSpeed(1.0f);
    for (int i = 0; i < 10; ++i)
    {
        actuator.Update(0.1f);
    }

    // 角加速度为 0，角速度无法变化
    EXPECT_NEAR(actuator.current().angular, 0.0f, kTolerance);
    EXPECT_TRUE(std::isfinite(actuator.current().linear));
}
