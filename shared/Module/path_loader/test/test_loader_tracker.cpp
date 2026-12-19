/**
* @file test_loader_tracker.cpp
* @brief path_loader -> path_tracker 集成测试。
*
* 只验证“解析出的 common::Path 可以直接驱动 Tracker 跑完”，
* 不重复覆盖各模块内部的几何/算法细节（那些有各自的单元测试）。
* 车辆模型与 path_tracker 的闭环测试一致：v=1 m/s、dt=0.01 s、L_d=0.5 m。
*/

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <vector>

#include "common/types.h"
#include "path_loader/loader.h"
#include "path_tracker/tracker.h"
#include "test_path_bytes.h"

namespace
{

using path_tracker::Tracker;
using path_tracker::TrackerState;

// 单轮车模型：用 Tracker 输出的 κ 积分位姿，返回是否在 max_steps 内完成
bool Drive(Tracker& tracker, common::Pose& pose, int max_steps)
{
    constexpr float kDt = 0.01f;
    constexpr float kSpeed = 1.0f;
    constexpr float kLookahead = 0.5f;
    for (int i = 0; i < max_steps; ++i)
    {
        const float kappa = tracker.Update(pose, kLookahead);
        if (!std::isfinite(kappa))
        {
            return false;
        }
        pose.px += kSpeed * std::cos(pose.yaw) * kDt;
        pose.py += kSpeed * std::sin(pose.yaw) * kDt;
        pose.yaw += kSpeed * kappa * kDt;
        if (tracker.state() == TrackerState::kFinished)
        {
            return true;
        }
    }
    return false;
}

}  // namespace

// SinglePass 直线 (0,0)->(5,0)：加载后从起点启动，应在 10 s 内跑完
TEST(PathLoaderTrackerTest, LoadedPathDrivesTracker)
{
    const std::vector<SegmentSpec> segments = {{0.0f, 0.0f, 0.0f}, {5.0f, 0.0f, 0.0f}};
    const std::vector<uint8_t> data = MakeV2(segments, 1, 0);

    common::Path path;
    ASSERT_EQ(path_loader::LoadFromMemory(data.data(), data.size(), &path),
              path_loader::LoadStatus::kOk);
    ASSERT_EQ(path.segments.size(), 2u);

    Tracker tracker;
    common::Pose pose = {0.0f, 0.0f, 0.0f};
    ASSERT_TRUE(tracker.Start(path, pose));
    EXPECT_EQ(tracker.state(), TrackerState::kRunning);
    EXPECT_TRUE(Drive(tracker, pose, 1000));
    EXPECT_EQ(tracker.state(), TrackerState::kFinished);
}

// Closed 方形：加载后从首点出发，走完一圈（含闭合段）应进入 kFinished
TEST(PathLoaderTrackerTest, LoadedClosedPathDrivesTracker)
{
    const std::vector<SegmentSpec> segments = {
        {0.0f, 0.0f, 0.0f}, {2.0f, 0.0f, 0.0f}, {2.0f, 2.0f, 0.0f}, {0.0f, 2.0f, 0.0f}};
    const std::vector<uint8_t> data = MakeV2(segments, 1, 2);

    common::Path path;
    ASSERT_EQ(path_loader::LoadFromMemory(data.data(), data.size(), &path),
              path_loader::LoadStatus::kOk);

    Tracker tracker;
    common::Pose pose = {0.0f, 0.0f, 0.0f};
    ASSERT_TRUE(tracker.Start(path, pose));
    EXPECT_TRUE(Drive(tracker, pose, 2000));
    EXPECT_EQ(tracker.state(), TrackerState::kFinished);
}
