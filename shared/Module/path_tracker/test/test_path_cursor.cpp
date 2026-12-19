/**
* @file test_path_cursor.cpp
* @brief PathCursor 单元测试：虚拟段编号、跨段推进与三种路径形状。
*
* 重点验证：
*   - g=0 的接近段 + 路径段的编号与跨段行为；
*   - SinglePass / Closed / BackTrack 的段映射（含闭合段与反向段）；
*   - repetition、N=1、超出末端等边界。
* 直线断言用 1e-4；涉及圆弧的断言用 1e-3。
*/

#include <gtest/gtest.h>

#include <cmath>

#include "common/types.h"
#include "path_tracker/path_cursor.h"

namespace
{

using common::Path;
using common::PathShape;
using common::Point;

constexpr float kPi = 3.14159265358979323846f;
constexpr float kTolerance = 1e-4f;
constexpr float kArcTolerance = 1e-3f;

// 游标当前段、当前进度对应的实际点
Point CursorPoint(const path_tracker::PathCursor& cursor)
{
    return cursor.Current().PointAt(cursor.Offset());
}

void ExpectPoint(const Point& actual, float x, float y, float tolerance = kTolerance)
{
    EXPECT_NEAR(actual.x, x, tolerance);
    EXPECT_NEAR(actual.y, y, tolerance);
}

// 三点路径 (0,0)->(1,0)->(1,1)；末点 angle 设为 1.0，用来验证它不会被读取
Path ThreePointPath(PathShape shape, uint16_t repetition)
{
    Path path;
    path.segments = {{{0.0f, 0.0f}, 0.0f}, {{1.0f, 0.0f}, 0.0f}, {{1.0f, 1.0f}, 1.0f}};
    path.repetition = repetition;
    path.shape = shape;
    return path;
}

// 单位正方形（Closed），边长 1，总长 4
Path SquareClosed(uint16_t repetition)
{
    Path path;
    path.segments = {{{0.0f, 0.0f}, 0.0f},
                     {{1.0f, 0.0f}, 0.0f},
                     {{1.0f, 1.0f}, 0.0f},
                     {{0.0f, 1.0f}, 0.0f}};
    path.repetition = repetition;
    path.shape = PathShape::Closed;
    return path;
}

// 半径 1 的圆（两点各带 180°），Closed 时首尾各一段半圆
Path CircleClosed(uint16_t repetition)
{
    Path path;
    path.segments = {{{1.0f, 0.0f}, kPi}, {{-1.0f, 0.0f}, kPi}};
    path.repetition = repetition;
    path.shape = PathShape::Closed;
    return path;
}

}  // namespace

// SinglePass 从接近段跨入路径段：1.5 应落在第 1 段中点 (0.5,0)
TEST(PathCursorTest, SinglePassTraversal)
{
    const Path path = ThreePointPath(PathShape::SinglePass, 1);
    path_tracker::PathCursor cursor(path, {-1.0f, 0.0f});

    cursor.Advance(1.5f);
    ExpectPoint(CursorPoint(cursor), 0.5f, 0.0f);

    // 再推进 3.5 后总位移 5，应钳制在终点 (1,1)
    cursor.Advance(3.5f);
    ExpectPoint(CursorPoint(cursor), 1.0f, 1.0f);
    EXPECT_TRUE(cursor.AtEnd());
}

// SinglePass 忽略 repetition：1 与 5 的走法完全一致
TEST(PathCursorTest, SinglePassIgnoresRepetition)
{
    const Path once = ThreePointPath(PathShape::SinglePass, 1);
    const Path five = ThreePointPath(PathShape::SinglePass, 5);
    path_tracker::PathCursor a(once, {-1.0f, 0.0f});
    path_tracker::PathCursor b(five, {-1.0f, 0.0f});

    a.Advance(1.5f);
    b.Advance(1.5f);
    ExpectPoint(CursorPoint(a), CursorPoint(b).x, CursorPoint(b).y);

    a.Advance(5.0f);
    b.Advance(5.0f);
    ExpectPoint(CursorPoint(a), CursorPoint(b).x, CursorPoint(b).y);
    EXPECT_TRUE(a.AtEnd());
    EXPECT_TRUE(b.AtEnd());
}

// BackTrack 一次：去程 (0,0)->(1,1)，回程沿原路返回；三段检查不同位置
TEST(PathCursorTest, BackTrackSinglePass)
{
    const Path path = ThreePointPath(PathShape::BackTrack, 1);

    {
        path_tracker::PathCursor cursor(path, {0.0f, 0.0f});
        cursor.Advance(2.5f);  // 去程第 2 段中点
        ExpectPoint(CursorPoint(cursor), 1.0f, 0.5f);
    }
    {
        path_tracker::PathCursor cursor(path, {0.0f, 0.0f});
        cursor.Advance(3.5f);  // 回程第 1 段中点
        ExpectPoint(CursorPoint(cursor), 0.5f, 0.0f);
    }
    {
        path_tracker::PathCursor cursor(path, {0.0f, 0.0f});
        cursor.Advance(4.0f);  // 恰好回到起点
        ExpectPoint(CursorPoint(cursor), 0.0f, 0.0f);
        EXPECT_TRUE(cursor.AtEnd());
    }
}

// BackTrack 重复 2 次：走过一整趟（总长 4）后回到起点，但还没结束
TEST(PathCursorTest, BackTrackRepeated)
{
    const Path path = ThreePointPath(PathShape::BackTrack, 2);
    path_tracker::PathCursor cursor(path, {0.0f, 0.0f});
    cursor.Advance(4.0f);
    ExpectPoint(CursorPoint(cursor), 0.0f, 0.0f);
    EXPECT_FALSE(cursor.AtEnd());
}

// BackTrack 的反向弧：反向段角度取反，中点到原点距离应为 1
TEST(PathCursorTest, BackTrackReverseArc)
{
    Path path;
    path.segments = {{{1.0f, 0.0f}, kPi / 2.0f}, {{0.0f, 1.0f}, kPi / 2.0f}};
    path.repetition = 1;
    path.shape = PathShape::BackTrack;

    // 先去完 1/4 圆弧，再走反向段的一半
    path_tracker::PathCursor cursor(path, {1.0f, 0.0f});
    cursor.Advance(kPi / 2.0f + kPi / 4.0f);
    const Point point = CursorPoint(cursor);
    EXPECT_NEAR(std::sqrt(point.x * point.x + point.y * point.y), 1.0f, kArcTolerance);
    ExpectPoint(point, std::sqrt(0.5f), std::sqrt(0.5f), kArcTolerance);
}

// Closed 正方形：第 4 段是闭合段 (0,1)->(0,0)，第 2 圈回到第 1 段
TEST(PathCursorTest, ClosedSquare)
{
    const Path path = SquareClosed(2);

    {
        path_tracker::PathCursor cursor(path, {0.0f, 0.0f});
        cursor.Advance(3.5f);  // 3 段整 + 闭合段一半
        ExpectPoint(CursorPoint(cursor), 0.0f, 0.5f);
    }
    {
        path_tracker::PathCursor cursor(path, {0.0f, 0.0f});
        cursor.Advance(4.5f);  // 第 2 圈第 1 段一半
        ExpectPoint(CursorPoint(cursor), 0.5f, 0.0f);
    }
}

// Closed 圆：两个半圆；验证越过 180° 与 540° 时的取点
TEST(PathCursorTest, ClosedCircle)
{
    const Path path = CircleClosed(1);

    {
        path_tracker::PathCursor cursor(path, {1.0f, 0.0f});
        cursor.Advance(kPi / 2.0f);
        ExpectPoint(CursorPoint(cursor), 0.0f, 1.0f, kArcTolerance);
    }
    {
        path_tracker::PathCursor cursor(path, {1.0f, 0.0f});
        cursor.Advance(1.5f * kPi);
        ExpectPoint(CursorPoint(cursor), 0.0f, -1.0f, kArcTolerance);
    }
}

// repetition = 0 与 1 等价（Closed 与 BackTrack 各验证一次）
TEST(PathCursorTest, ZeroRepetitionTreatedAsOne)
{
    const Path closed_zero = SquareClosed(0);
    const Path closed_one = SquareClosed(1);
    path_tracker::PathCursor a(closed_zero, {0.0f, 0.0f});
    path_tracker::PathCursor b(closed_one, {0.0f, 0.0f});
    a.Advance(3.5f);
    b.Advance(3.5f);
    ExpectPoint(CursorPoint(a), CursorPoint(b).x, CursorPoint(b).y);

    const Path backtrack_zero = ThreePointPath(PathShape::BackTrack, 0);
    const Path backtrack_one = ThreePointPath(PathShape::BackTrack, 1);
    path_tracker::PathCursor c(backtrack_zero, {0.0f, 0.0f});
    path_tracker::PathCursor d(backtrack_one, {0.0f, 0.0f});
    c.Advance(4.0f);
    d.Advance(4.0f);
    ExpectPoint(CursorPoint(c), CursorPoint(d).x, CursorPoint(d).y);
    EXPECT_TRUE(c.AtEnd());
    EXPECT_TRUE(d.AtEnd());
}

// 单点路径：只有接近段，到达 P0 后立即结束
TEST(PathCursorTest, SinglePointPath)
{
    Path path;
    path.segments = {{{1.0f, 0.0f}, 0.0f}};
    path.repetition = 1;
    path.shape = PathShape::Closed;

    path_tracker::PathCursor cursor(path, {0.0f, 0.0f});
    cursor.Advance(0.5f);
    ExpectPoint(CursorPoint(cursor), 0.5f, 0.0f);
    EXPECT_FALSE(cursor.AtEnd());

    cursor.Advance(0.5f);
    ExpectPoint(CursorPoint(cursor), 1.0f, 0.0f);
    EXPECT_TRUE(cursor.AtEnd());
}

// 推进量远超总长时，应钳制在终点而不是越界
TEST(PathCursorTest, AdvanceBeyondEndIsClamped)
{
    const Path path = ThreePointPath(PathShape::SinglePass, 1);
    path_tracker::PathCursor cursor(path, {0.0f, 0.0f});
    cursor.Advance(100.0f);
    ExpectPoint(CursorPoint(cursor), 1.0f, 1.0f);
    EXPECT_TRUE(cursor.AtEnd());
}
