/**
* @file test_speed_planner.cpp
* @brief SpeedPlanner 单元测试：加速度限幅的线速度斜坡与输入消毒。
*
* 不涉及角速度（由 Actuator 测试覆盖）。所有计算都是一次线性斜坡，
* 容差取 1e-5；期望值由 accel/decel × dt 直接给出。
*/

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "actuator/speed_planner.h"

namespace
{

using actuator::SpeedPlanner;

constexpr float kTolerance = 1e-5f;

// 构造限值：min_speed 固定为 0（不倒车），其余由参数给出
SpeedPlanner::Limits MakeLimits(float max_speed, float accel, float decel)
{
    SpeedPlanner::Limits limits;
    limits.min_speed = 0.0f;
    limits.max_speed = max_speed;
    limits.max_acceleration = accel;
    limits.max_deceleration = decel;
    return limits;
}

}  // namespace

// 默认构造后静止：当前速度、目标、输出都为 0
TEST(SpeedPlannerTest, DefaultsAtRest)
{
    SpeedPlanner planner;
    EXPECT_NEAR(planner.CurrentSpeed(), 0.0f, kTolerance);
    EXPECT_NEAR(planner.TargetSpeed(), 0.0f, kTolerance);
    EXPECT_NEAR(planner.Update(0.1f), 0.0f, kTolerance);
}

// 目标在限值内也不能瞬间到达：0.5 m/s² × 0.1 s = 0.05 每拍，20 拍后到 1.0
TEST(SpeedPlannerTest, RampsTowardTarget)
{
    SpeedPlanner planner(MakeLimits(1.0f, 0.5f, 1.0f));
    planner.SetTargetSpeed(1.0f);

    EXPECT_NEAR(planner.Update(0.1f), 0.05f, kTolerance);
    EXPECT_NEAR(planner.Update(0.1f), 0.10f, kTolerance);

    for (int i = 0; i < 18; ++i)
    {
        planner.Update(0.1f);
    }
    EXPECT_NEAR(planner.CurrentSpeed(), 1.0f, kTolerance);
    EXPECT_NEAR(planner.Update(0.1f), 1.0f, kTolerance);
}

// 减速使用 max_deceleration：1.0 - 2.0 × 0.1 = 0.8
TEST(SpeedPlannerTest, UsesDecelerationWhenSlowing)
{
    SpeedPlanner planner(MakeLimits(1.0f, 0.5f, 2.0f));
    planner.SetCurrentSpeed(1.0f);
    planner.SetTargetSpeed(0.0f);

    EXPECT_NEAR(planner.Update(0.1f), 0.8f, kTolerance);
}

// 目标超范围时夹到 [min_speed, max_speed]，不原样保存
TEST(SpeedPlannerTest, ClampsOutOfRangeTargets)
{
    SpeedPlanner planner(MakeLimits(0.5f, 1.0f, 1.0f));

    planner.SetTargetSpeed(10.0f);
    EXPECT_NEAR(planner.TargetSpeed(), 0.5f, kTolerance);

    planner.SetTargetSpeed(-10.0f);
    EXPECT_NEAR(planner.TargetSpeed(), 0.0f, kTolerance);
}

// NaN/Inf 目标按 0（停车）处理，并继续按减速度斜坡过渡
TEST(SpeedPlannerTest, NonFiniteTargetTreatedAsZero)
{
    SpeedPlanner planner(MakeLimits(1.0f, 1.0f, 1.0f));
    planner.SetCurrentSpeed(0.5f);

    planner.SetTargetSpeed(std::numeric_limits<float>::quiet_NaN());
    EXPECT_NEAR(planner.TargetSpeed(), 0.0f, kTolerance);
    EXPECT_NEAR(planner.Update(0.1f), 0.4f, kTolerance);

    planner.SetTargetSpeed(std::numeric_limits<float>::infinity());
    EXPECT_NEAR(planner.TargetSpeed(), 0.0f, kTolerance);
}

// dt 为 0、负数、NaN、Inf 时都不得推进速度
TEST(SpeedPlannerTest, InvalidDtLeavesSpeedUnchanged)
{
    SpeedPlanner planner(MakeLimits(1.0f, 1.0f, 1.0f));
    planner.SetCurrentSpeed(0.5f);
    planner.SetTargetSpeed(1.0f);

    EXPECT_NEAR(planner.Update(0.0f), 0.5f, kTolerance);
    EXPECT_NEAR(planner.Update(-0.1f), 0.5f, kTolerance);
    EXPECT_NEAR(planner.Update(std::numeric_limits<float>::quiet_NaN()), 0.5f, kTolerance);
    EXPECT_NEAR(planner.Update(std::numeric_limits<float>::infinity()), 0.5f, kTolerance);
}

// 限值消毒：NaN 保留旧值、负加速度按 0、Inf 保留旧值；
// 加速度为 0 时目标 1.0 也只能保持 0。
TEST(SpeedPlannerTest, SanitizesInvalidLimits)
{
    SpeedPlanner planner;  // 默认 max_speed=0.5, accel=0.5, decel=1.0

    SpeedPlanner::Limits limits;
    limits.min_speed = std::numeric_limits<float>::quiet_NaN();
    limits.max_speed = std::numeric_limits<float>::quiet_NaN();
    limits.max_acceleration = -1.0f;
    limits.max_deceleration = std::numeric_limits<float>::infinity();
    planner.SetLimits(limits);

    // max_speed/ min_speed 为 NaN 时保留旧值，负加速度按 0，Inf 减速保留旧值
    planner.SetTargetSpeed(1.0f);
    EXPECT_NEAR(planner.TargetSpeed(), 0.5f, kTolerance);
    EXPECT_NEAR(planner.Update(1.0f), 0.0f, kTolerance);
}

// min_speed > max_speed 时把 min 钳到 max，目标 0.8 最终落到 0.5
TEST(SpeedPlannerTest, MinGreaterThanMaxIsClamped)
{
    SpeedPlanner planner;
    SpeedPlanner::Limits limits = MakeLimits(0.5f, 1.0f, 1.0f);
    limits.min_speed = 0.8f;
    planner.SetLimits(limits);

    planner.SetTargetSpeed(0.8f);
    EXPECT_NEAR(planner.TargetSpeed(), 0.5f, kTolerance);
}

// 运行中收紧 max_speed：当前速度与目标都应立即被夹到新上限
TEST(SpeedPlannerTest, LoweringMaxSpeedClampsCurrentAndTarget)
{
    SpeedPlanner planner(MakeLimits(1.0f, 10.0f, 10.0f));
    planner.SetTargetSpeed(1.0f);
    planner.Update(1.0f);
    EXPECT_NEAR(planner.CurrentSpeed(), 1.0f, kTolerance);

    planner.SetLimits(MakeLimits(0.2f, 10.0f, 10.0f));
    EXPECT_NEAR(planner.CurrentSpeed(), 0.2f, kTolerance);
    EXPECT_NEAR(planner.TargetSpeed(), 0.2f, kTolerance);
}
