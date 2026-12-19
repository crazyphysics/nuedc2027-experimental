/**
* @file test_tracker.cpp
* @brief Tracker 闭环仿真测试（单轮车模型）。
*
* 每拍用 Tracker 输出的曲率 κ 积分车辆位姿：
*   x += v·cosψ·dt, y += v·sinψ·dt, ψ += v·κ·dt
* 取 v = 1 m/s、dt = 0.01 s、前视距离 L_d = 0.5 m（另有说明除外）。
* 收敛类断言用 1e-3/0.05 的工程容差，而非几何精确值。
*/

#include <gtest/gtest.h>

#include <cmath>

#include "common/types.h"
#include "path_tracker/chassis.h"
#include "path_tracker/tracker.h"

namespace
{

using common::Path;
using common::PathShape;
using common::Pose;

constexpr float kPi = 3.14159265358979323846f;
constexpr float kTolerance = 1e-3f;

struct SimState
{
    float x;
    float y;
    float yaw;
};

// 单轮车模型闭环仿真：每步先由 Tracker 给出曲率，再按曲率积分位姿。
// 返回 true 表示在 max_time 内进入 kFinished；observer 可在每拍观察状态。
template <typename Observer>
bool Drive(path_tracker::Tracker& tracker, SimState& state, float max_time, float lookahead,
           Observer observer)
{
    constexpr float kDt = 0.01f;
    constexpr float kSpeed = 1.0f;
    for (float t = 0.0f; t < max_time; t += kDt)
    {
        const Pose pose = {state.x, state.y, state.yaw};
        const float kappa = tracker.Update(pose, lookahead);
        observer(state, kappa);
        state.x += kSpeed * std::cos(state.yaw) * kDt;
        state.y += kSpeed * std::sin(state.yaw) * kDt;
        state.yaw += kSpeed * kappa * kDt;
        if (tracker.state() == path_tracker::TrackerState::kFinished)
        {
            return true;
        }
    }
    return false;
}

// (0,0)->(10,0) 的 SinglePass 直线，用于收敛与状态机测试
Path LinePath()
{
    Path path;
    path.segments = {{{0.0f, 0.0f}, 0.0f}, {{10.0f, 0.0f}, 0.0f}};
    path.repetition = 1;
    path.shape = PathShape::SinglePass;
    return path;
}

}  // namespace

// 空路径：Start 失败、状态保持 kIdle、Update 返回 0
TEST(TrackerTest, EmptyPathRejected)
{
    const Path path{};
    const Pose pose = {0.0f, 0.0f, 0.0f};

    path_tracker::Tracker tracker;
    EXPECT_FALSE(tracker.Start(path, pose));
    EXPECT_EQ(tracker.state(), path_tracker::TrackerState::kIdle);
    EXPECT_NEAR(tracker.Update(pose, 0.5f), 0.0f, kTolerance);
}

// 状态机：启动前与完成后 Update 都应返回 0 且不改变状态
TEST(TrackerTest, UpdateOutsideRunningReturnsZero)
{
    const Path path = LinePath();
    const Pose pose = {0.0f, 0.0f, 0.0f};

    path_tracker::Tracker tracker;
    EXPECT_NEAR(tracker.Update(pose, 0.5f), 0.0f, kTolerance);
    EXPECT_EQ(tracker.state(), path_tracker::TrackerState::kIdle);

    ASSERT_TRUE(tracker.Start(path, pose));
    SimState state = {0.0f, 0.0f, 0.0f};
    ASSERT_TRUE(Drive(tracker, state, 30.0f, 0.5f, [](const SimState&, float) {}));
    ASSERT_EQ(tracker.state(), path_tracker::TrackerState::kFinished);

    EXPECT_NEAR(tracker.Update(Pose{state.x, state.y, state.yaw}, 0.5f), 0.0f, kTolerance);
    EXPECT_EQ(tracker.state(), path_tracker::TrackerState::kFinished);
}

// 从 y=1 起步：x>5 后横向误差应小于 0.05 m，并在 30 s 内完成
TEST(TrackerTest, ConvergesToStraightLine)
{
    const Path path = LinePath();
    path_tracker::Tracker tracker;
    SimState state = {0.0f, 1.0f, 0.0f};
    ASSERT_TRUE(tracker.Start(path, Pose{state.x, state.y, state.yaw}));

    bool converged_after_half = true;
    bool reached_half = false;
    const bool finished = Drive(tracker, state, 30.0f, 0.5f,
                                [&](const SimState& current, float)
                                {
                                    if (current.x > 5.0f)
                                    {
                                        reached_half = true;
                                        if (std::fabs(current.y) >= 0.05f)
                                        {
                                            converged_after_half = false;
                                        }
                                    }
                                });

    EXPECT_TRUE(finished);
    EXPECT_TRUE(reached_half);
    EXPECT_TRUE(converged_after_half);
}

// 半径 5 m 的圆：运行中到原点距离的平均偏差应小于 0.05 m，40 s 内完成一圈
TEST(TrackerTest, TracksClosedCircle)
{
    Path path;
    path.segments = {{{5.0f, 0.0f}, kPi}, {{-5.0f, 0.0f}, kPi}};
    path.repetition = 1;
    path.shape = PathShape::Closed;

    path_tracker::Tracker tracker;
    SimState state = {5.0f, 0.0f, kPi / 2.0f};
    ASSERT_TRUE(tracker.Start(path, Pose{state.x, state.y, state.yaw}));

    double deviation_sum = 0.0;
    int sample_count = 0;
    const bool finished = Drive(tracker, state, 40.0f, 0.5f,
                                [&](const SimState& current, float)
                                {
                                    const double radius =
                                        std::sqrt(current.x * current.x + current.y * current.y);
                                    deviation_sum += std::fabs(radius - 5.0);
                                    ++sample_count;
                                });

    EXPECT_TRUE(finished);
    ASSERT_GT(sample_count, 0);
    EXPECT_LT(deviation_sum / sample_count, 0.05);
}

// 从 (-3,2) 出发：先走接近段再进入路径，60 s 内应完成
TEST(TrackerTest, ApproachesFromFarAway)
{
    Path path;
    path.segments = {{{0.0f, 0.0f}, 0.0f}, {{5.0f, 0.0f}, 0.0f}};
    path.repetition = 1;
    path.shape = PathShape::SinglePass;

    path_tracker::Tracker tracker;
    SimState state = {-3.0f, 2.0f, 0.0f};
    ASSERT_TRUE(tracker.Start(path, Pose{state.x, state.y, state.yaw}));
    EXPECT_TRUE(Drive(tracker, state, 60.0f, 0.5f, [](const SimState&, float) {}));
    EXPECT_EQ(tracker.state(), path_tracker::TrackerState::kFinished);
}

// 领结形自交路径：位于交叉点上时，窗口机制不能跳到另一条对角线上。
// 若误跳，κ 会明显非零；这里要求 |κ| < 1e-3。
TEST(TrackerTest, DoesNotJumpAcrossSelfIntersection)
{
    Path path;
    path.segments = {{{0.0f, 0.0f}, 0.0f},
                     {{2.0f, 2.0f}, 0.0f},
                     {{2.0f, 0.0f}, 0.0f},
                     {{0.0f, 2.0f}, 0.0f}};
    path.repetition = 1;
    path.shape = PathShape::Closed;

    path_tracker::Tracker tracker;
    ASSERT_TRUE(tracker.Start(path, Pose{0.0f, 0.0f, kPi / 4.0f}));
    const float kappa = tracker.Update(Pose{1.0f, 1.0f, kPi / 4.0f}, 0.5f);
    EXPECT_LT(std::fabs(kappa), 1e-3f);
}

// 跑完后重置到初始位姿再 Start：应回到 kRunning 并能再次跑完
TEST(TrackerTest, RestartAfterFinished)
{
    Path path;
    path.segments = {{{0.0f, 0.0f}, 0.0f}, {{2.0f, 0.0f}, 0.0f}};
    path.repetition = 1;
    path.shape = PathShape::SinglePass;

    path_tracker::Tracker tracker;
    SimState state = {0.0f, 0.0f, 0.0f};
    ASSERT_TRUE(tracker.Start(path, Pose{state.x, state.y, state.yaw}));
    ASSERT_TRUE(Drive(tracker, state, 30.0f, 0.5f, [](const SimState&, float) {}));
    ASSERT_EQ(tracker.state(), path_tracker::TrackerState::kFinished);

    state = {0.0f, 0.0f, 0.0f};
    ASSERT_TRUE(tracker.Start(path, Pose{state.x, state.y, state.yaw}));
    EXPECT_EQ(tracker.state(), path_tracker::TrackerState::kRunning);
    EXPECT_TRUE(Drive(tracker, state, 30.0f, 0.5f, [](const SimState&, float) {}));
    EXPECT_EQ(tracker.state(), path_tracker::TrackerState::kFinished);
}
