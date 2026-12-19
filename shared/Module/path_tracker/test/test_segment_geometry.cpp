/**
* @file test_segment_geometry.cpp
* @brief SegmentGeometry 单元测试：直线/圆弧的构造、取点与投影。
*
* 只测单段几何，不涉及路径遍历或跟踪。直线/短弧用 1e-4 容差；
* 大圆弧与长度一致性用 1e-3，覆盖 float 三角函数误差。
*/

#include <gtest/gtest.h>

#include <cmath>

#include "common/types.h"
#include "path_tracker/segment_geometry.h"

namespace
{

constexpr float kPi = 3.14159265358979323846f;
constexpr float kTolerance = 1e-4f;

// 点到原点距离，用于验证圆弧上的点都落在指定半径的圆上
float DistanceToOrigin(common::Point p)
{
    return std::sqrt(p.x * p.x + p.y * p.y);
}

}  // namespace

// 直线 (0,0)->(3,4)：长度、弧长取点、以及线上/线外投影的三类结果
TEST(SegmentGeometryTest, Line)
{
    const path_tracker::SegmentGeometry line({0.0f, 0.0f}, {3.0f, 4.0f}, 0.0f);
    EXPECT_NEAR(line.Length(), 5.0f, kTolerance);

    const common::Point mid = line.PointAt(2.5f);
    EXPECT_NEAR(mid.x, 1.5f, kTolerance);
    EXPECT_NEAR(mid.y, 2.0f, kTolerance);

    // (3,0) 投影到 0.36 处 -> s=1.8，最近点 (1.08,1.44)，距离平方 5.76
    const path_tracker::Projection projection = line.Project({3.0f, 0.0f});
    EXPECT_NEAR(projection.s, 1.8f, kTolerance);
    EXPECT_NEAR(projection.distance_sq, 5.76f, kTolerance);

    // 超出端点的投影应钳制到 [0, Length()]
    EXPECT_NEAR(line.Project({6.0f, 8.0f}).s, 5.0f, kTolerance);
    EXPECT_NEAR(line.Project({-1.0f, 0.0f}).s, 0.0f, kTolerance);
}

// 逆时针 1/4 圆 (1,0)->(0,1)：圆心应为原点，所有取点在单位圆上
TEST(SegmentGeometryTest, QuarterCircleCounterClockwise)
{
    const path_tracker::SegmentGeometry arc({1.0f, 0.0f}, {0.0f, 1.0f}, kPi / 2.0f);
    EXPECT_NEAR(arc.Length(), kPi / 2.0f, kTolerance);

    for (int i = 0; i <= 10; ++i)
    {
        const float s = arc.Length() * static_cast<float>(i) / 10.0f;
        EXPECT_NEAR(DistanceToOrigin(arc.PointAt(s)), 1.0f, kTolerance);
    }

    const common::Point mid = arc.PointAt(kPi / 4.0f);
    EXPECT_NEAR(mid.x, std::sqrt(0.5f), kTolerance);
    EXPECT_NEAR(mid.y, std::sqrt(0.5f), kTolerance);

    // (2,0) 的角距为 0，投影应落在起点
    EXPECT_NEAR(arc.Project({2.0f, 0.0f}).s, 0.0f, kTolerance);
}

// 顺时针 1/4 圆：验证 sgn(θ) 对圆心位置与取点方向的处理
TEST(SegmentGeometryTest, QuarterCircleClockwise)
{
    const path_tracker::SegmentGeometry arc({0.0f, 1.0f}, {1.0f, 0.0f}, -kPi / 2.0f);
    EXPECT_NEAR(arc.Length(), kPi / 2.0f, kTolerance);

    const common::Point mid = arc.PointAt(arc.Length() / 2.0f);
    EXPECT_NEAR(mid.x, std::sqrt(0.5f), kTolerance);
    EXPECT_NEAR(mid.y, std::sqrt(0.5f), kTolerance);

    for (int i = 0; i <= 10; ++i)
    {
        const float s = arc.Length() * static_cast<float>(i) / 10.0f;
        EXPECT_NEAR(DistanceToOrigin(arc.PointAt(s)), 1.0f, kTolerance);
    }
}

// |θ| = 3π/2 的大圆弧：投影必须用归一化角距判断，而不是 atan2 的 (-π,π]
TEST(SegmentGeometryTest, LargeArc)
{
    const path_tracker::SegmentGeometry arc({1.0f, 0.0f}, {0.0f, -1.0f}, 1.5f * kPi);
    EXPECT_NEAR(arc.Length(), 1.5f * kPi, kTolerance);

    for (int i = 0; i <= 10; ++i)
    {
        const float s = arc.Length() * static_cast<float>(i) / 10.0f;
        EXPECT_NEAR(DistanceToOrigin(arc.PointAt(s)), 1.0f, kTolerance);
    }

    // 225° 位于圆弧上，弧长占比应为 225/270
    const float angle_225 = 225.0f * kPi / 180.0f;
    const path_tracker::Projection p225 =
        arc.Project({2.0f * std::cos(angle_225), 2.0f * std::sin(angle_225)});
    EXPECT_NEAR(p225.s / arc.Length(), 225.0f / 270.0f, 1e-3f);

    // 300° 已越过终点 30°、离起点 60°，应钳制到 s = Length()
    const float angle_300 = 300.0f * kPi / 180.0f;
    const path_tracker::Projection p300 =
        arc.Project({2.0f * std::cos(angle_300), 2.0f * std::sin(angle_300)});
    EXPECT_NEAR(p300.s, arc.Length(), 1e-3f);
}

// |θ| 小于 kAngleEpsilon 时按直线处理
TEST(SegmentGeometryTest, TinyAngleTreatedAsLine)
{
    const path_tracker::SegmentGeometry segment({0.0f, 0.0f}, {2.0f, 0.0f}, 1e-5f);
    EXPECT_NEAR(segment.Length(), 2.0f, kTolerance);
}

// 起终点重合：长度 0，投影不得产生除零或 NaN
TEST(SegmentGeometryTest, ZeroChord)
{
    const path_tracker::SegmentGeometry segment({1.0f, 1.0f}, {1.0f, 1.0f}, 1.0f);
    EXPECT_NEAR(segment.Length(), 0.0f, kTolerance);

    const common::Point at = segment.PointAt(5.0f);
    EXPECT_NEAR(at.x, 1.0f, kTolerance);
    EXPECT_NEAR(at.y, 1.0f, kTolerance);

    const path_tracker::Projection projection = segment.Project({2.0f, 1.0f});
    EXPECT_FALSE(std::isnan(projection.s));
    EXPECT_FALSE(std::isnan(projection.distance_sq));
    EXPECT_NEAR(projection.s, 0.0f, kTolerance);
    EXPECT_NEAR(projection.distance_sq, 1.0f, kTolerance);
}

// 弧长必须等于 R|θ|；遍历不同弦长与圆心角组合
TEST(SegmentGeometryTest, ArcLengthMatchesRadiusTimesAngle)
{
    const float chords[] = {0.5f, 1.0f, 2.0f};
    const float thetas[] = {0.3f, 1.0f, 2.5f};
    for (float chord : chords)
    {
        for (float theta : thetas)
        {
            const float radius = chord / (2.0f * std::sin(0.5f * std::fabs(theta)));
            const path_tracker::SegmentGeometry segment({0.0f, 0.0f}, {chord, 0.0f}, theta);
            EXPECT_NEAR(segment.Length(), radius * std::fabs(theta), 1e-3f);
        }
    }
}
