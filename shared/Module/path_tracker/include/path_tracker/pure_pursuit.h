#ifndef PATH_TRACKER_PURE_PURSUIT_H_
#define PATH_TRACKER_PURE_PURSUIT_H_

#include <cmath>

#include "common/types.h"

namespace path_tracker
{

constexpr float kMinDistanceSq = 1e-12f;  // 前视点与车重合时的判定阈值

// 纯追踪曲率：把前视点 target 变换到车体系，返回 κ = 2·y_l / (x_l² + y_l²)。
// 分母用前视点的实际欧氏距离平方（弧长前视点的直线距离一般不等于 L_d），
// 这样得到的圆恰好经过该点。正曲率表示左转（逆时针）。
inline float PurePursuitCurvature(const common::Pose& pose, common::Point target)
{
    const float dx = target.x - pose.px;
    const float dy = target.y - pose.py;
    const float cos_yaw = std::cos(pose.yaw);
    const float sin_yaw = std::sin(pose.yaw);

    // 车体系：x 前、y 左
    const float x_local = cos_yaw * dx + sin_yaw * dy;
    const float y_local = -sin_yaw * dx + cos_yaw * dy;
    const float distance_sq = x_local * x_local + y_local * y_local;

    if (distance_sq < kMinDistanceSq)
    {
        return 0.0f;
    }
    return 2.0f * y_local / distance_sq;
}

}  // namespace path_tracker

#endif  // PATH_TRACKER_PURE_PURSUIT_H_
