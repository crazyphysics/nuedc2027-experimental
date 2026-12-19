/**
* @file test_pure_pursuit_chassis.cpp
* @brief 纯函数单元测试：纯追踪曲率公式与底盘换算。
*
* 曲率 κ = 2·y_l / (x_l² + y_l²)，正值为左转；
* 底盘换算验证 ω = v·κ 与 δ = atan(κL)。容差 1e-4（无迭代计算）。
*/

#include <gtest/gtest.h>

#include <cmath>

#include "common/types.h"
#include "path_tracker/chassis.h"
#include "path_tracker/pure_pursuit.h"

namespace
{

constexpr float kTolerance = 1e-4f;

constexpr float kPi = 3.14159265358979323846f;

}  // namespace

// 目标在车头正前方时 y_l = 0，曲率应为 0
TEST(PurePursuitTest, StraightAheadGivesZeroCurvature)
{
    const common::Pose pose = {0.0f, 0.0f, 0.0f};
    EXPECT_NEAR(path_tracker::PurePursuitCurvature(pose, {5.0f, 0.0f}), 0.0f, kTolerance);
}

// (1,±1) 的 d²=2，y_l=±1 -> κ=±1；正负号对应左右转
TEST(PurePursuitTest, LeftAndRightTargets)
{
    const common::Pose pose = {0.0f, 0.0f, 0.0f};
    EXPECT_NEAR(path_tracker::PurePursuitCurvature(pose, {1.0f, 1.0f}), 1.0f, kTolerance);
    EXPECT_NEAR(path_tracker::PurePursuitCurvature(pose, {1.0f, -1.0f}), -1.0f, kTolerance);
}

// 车头朝 +y 时，目标 (-1,1) 位于车体左前方，κ 应为 +1
TEST(PurePursuitTest, RotatedPose)
{
    const common::Pose pose = {0.0f, 0.0f, kPi / 2.0f};
    EXPECT_NEAR(path_tracker::PurePursuitCurvature(pose, {-1.0f, 1.0f}), 1.0f, kTolerance);
}

// (2,0) 朝 +y，目标 (0,2)：d²=8、y_l=2 -> κ=0.5，验证车体系变换
TEST(PurePursuitTest, CircleConsistency)
{
    const common::Pose pose = {2.0f, 0.0f, kPi / 2.0f};
    EXPECT_NEAR(path_tracker::PurePursuitCurvature(pose, {0.0f, 2.0f}), 0.5f, kTolerance);
}

// 前视点与车重合时距离平方过小，应返回 0 而不是除零
TEST(PurePursuitTest, TargetOnVehicle)
{
    const common::Pose pose = {1.0f, 2.0f, 0.7f};
    EXPECT_NEAR(path_tracker::PurePursuitCurvature(pose, {1.0f, 2.0f}), 0.0f, kTolerance);
}

// 差速底盘：ω = v·κ = 2 * 0.5 = 1
TEST(ChassisTest, DiffDriveOmega)
{
    EXPECT_NEAR(path_tracker::DiffDriveOmega(0.5f, 2.0f), 1.0f, kTolerance);
}

// 阿克曼底盘：δ = atan(κL) = atan(1) = π/4
TEST(ChassisTest, AckermannSteeringAngle)
{
    EXPECT_NEAR(path_tracker::AckermannSteeringAngle(0.5f, 2.0f), kPi / 4.0f, kTolerance);
}
