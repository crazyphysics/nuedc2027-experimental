#ifndef COMMON_TYPES_H_
#define COMMON_TYPES_H_

#include <cstdint>
#include <vector>

namespace common
{

// 平面内的具体二维坐标，单位为米，odom 系 x 前、y 左
struct Point
{
    float x;
    float y;
};

// 一个路径点，以及从该点走到下一个路径点的圆弧圆心角
struct Segment
{
    Point start;
    float angle;  // 圆心角，单位弧度，正值逆时针；|angle| < 1e-4 视为直线
};

// 一段路径走到末尾后如何继续
enum class PathShape : uint16_t
{
    SinglePass = 0,  // 单次通过：只走一趟
    BackTrack,       // 折返：走到末尾后沿原路返回
    Closed           // 首尾闭合：最后一个点用末点的 angle 连回首点
};

// 路径：片段序列 + 重复次数 + 形状（决定走到末尾后怎么继续）
// 片段数量在运行时确定；SinglePass/BackTrack 的末点 angle 不参与几何。
// 使用方在 Tracker::Start 之后不得增删片段或让该对象失效。
struct Path
{
    std::vector<Segment> segments;
    uint16_t repetition;  // 重复次数；SinglePass 忽略，其余 0 视为 1
    PathShape shape;
};

// 平面位姿，单位 m/rad，odom 系
struct Pose
{
    float px;
    float py;
    float yaw;
};

}  // namespace common

#endif  // COMMON_TYPES_H_
