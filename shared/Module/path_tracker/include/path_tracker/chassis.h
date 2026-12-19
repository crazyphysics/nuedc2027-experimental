#ifndef PATH_TRACKER_CHASSIS_H_
#define PATH_TRACKER_CHASSIS_H_

#include <cmath>

namespace path_tracker
{

// 差速底盘：角速度 = 线速度 × 曲率
inline float DiffDriveOmega(float kappa, float v)
{
    return v * kappa;
}

// 阿克曼底盘：前轮转角 δ = atan(κL)，L 为轴距
inline float AckermannSteeringAngle(float kappa, float wheelbase)
{
    return std::atan(kappa * wheelbase);
}

}  // namespace path_tracker

#endif  // PATH_TRACKER_CHASSIS_H_
