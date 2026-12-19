#ifndef PATH_TRACKER_TRACKER_H_
#define PATH_TRACKER_TRACKER_H_

#include <optional>

#include "common/types.h"
#include "path_tracker/path_cursor.h"

namespace path_tracker
{

enum class TrackerState
{
    kIdle,      // 未启动
    kRunning,   // 跟踪中
    kFinished   // 已到达路径终点
};

// 跟踪器：Start 之后每个控制周期调用 Update，得到前视曲率 κ。
// 只输出曲率，不做速度规划与限幅；Path 的生命周期由调用方保证。
class Tracker
{
public:
    // 以当前位姿为接近段起点启动跟踪，同时也可用于重启（会重建游标）。
    // 路径为空时返回 false 且状态保持 kIdle。
    bool Start(const common::Path& path, const common::Pose& pose);

    // 每个控制周期调用一次：推进主游标、取弧长前视点、返回曲率。
    // 仅在 kRunning 时计算；Idle/Finished 时返回 0 且不改变状态。
    float Update(const common::Pose& pose, float lookahead_distance);
    TrackerState state() const;

private:
    std::optional<PathCursor> cursor_;
    TrackerState state_ = TrackerState::kIdle;
};

}  // namespace path_tracker

#endif  // PATH_TRACKER_TRACKER_H_
