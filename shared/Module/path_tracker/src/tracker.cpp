#include "path_tracker/tracker.h"

#include <algorithm>

#include "path_tracker/pure_pursuit.h"

namespace path_tracker
{

bool Tracker::Start(const common::Path& path, const common::Pose& pose)
{
    if (path.segments.empty())
    {
        cursor_.reset();
        state_ = TrackerState::kIdle;
        return false;
    }
    cursor_.emplace(path, common::Point{pose.px, pose.py});
    state_ = TrackerState::kRunning;
    return true;
}

float Tracker::Update(const common::Pose& pose, float lookahead_distance)
{
    if (state_ != TrackerState::kRunning)
    {
        return 0.0f;
    }

    // 1. 推进主游标：只在"当前段 + 下一段"的窗口内比较投影，
    //    且段内进度只增不减，避免自交路径上跳到交叉的另一条分支。
    PathCursor& cursor = *cursor_;
    const common::Point position = {pose.px, pose.py};
    for (;;)
    {
        const Projection projection = cursor.Current().Project(position);
        if (cursor.HasNext())
        {
            const Projection next = cursor.Next().Project(position);
            if (projection.s >= cursor.Current().Length() ||
                next.distance_sq <= projection.distance_sq)
            {
                cursor.NextSegment(next.s);
                continue;
            }
        }
        cursor.SetOffset(std::max(cursor.Offset(), projection.s));
        break;
    }

    // 2. 到达最后一段末尾即完成（本次调用仍照常返回曲率）
    if (cursor.AtEnd())
    {
        state_ = TrackerState::kFinished;
    }

    // 3. 前视点：拷贝游标后沿弧长推进 L_d，越过终点会自然钳制在终点
    PathCursor lookahead_cursor = cursor;
    lookahead_cursor.Advance(lookahead_distance);
    const common::Point target = lookahead_cursor.Current().PointAt(lookahead_cursor.Offset());

    // 4. 由位姿与前视点计算纯追踪曲率
    return PurePursuitCurvature(pose, target);
}

TrackerState Tracker::state() const
{
    return state_;
}

}  // namespace path_tracker
