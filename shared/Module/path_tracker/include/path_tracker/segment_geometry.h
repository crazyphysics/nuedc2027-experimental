#ifndef PATH_TRACKER_SEGMENT_GEOMETRY_H_
#define PATH_TRACKER_SEGMENT_GEOMETRY_H_

#include "common/types.h"

namespace path_tracker
{

constexpr float kAngleEpsilon = 1e-4f;  // |θ| 小于它按直线处理
constexpr float kMinChord = 1e-6f;      // 弦长小于它按零长度段处理

// 点到段的投影结果
struct Projection
{
    float s;           // 最近点在段内的弧长，范围 [0, Length()]
    float distance_sq;  // 点到最近点的距离平方
};

// 单段几何：构造时一次性算好弦长、半径、总弧长、圆心与起点极角，
// 之后只做查询，运行期不分配内存。
class SegmentGeometry
{
public:
    // 默认构造为位于原点的零长度段，仅用于成员占位
    SegmentGeometry() = default;
    SegmentGeometry(common::Point start, common::Point end, float theta);

    float Length() const;
    // 取段内弧长 s 处的点；s 自动钳制到 [0, Length()]
    common::Point PointAt(float s) const;
    // 把点 p 投影到段上，返回最近点的弧长与距离平方
    Projection Project(common::Point p) const;

private:
    enum class Type
    {
        kZeroLength,
        kLine,
        kArc
    };

    Type type_ = Type::kZeroLength;
    common::Point start_ = {0.0f, 0.0f};  // 段起点
    common::Point end_ = {0.0f, 0.0f};    // 段终点
    float chord_ = 0.0f;                  // 弦长
    float theta_ = 0.0f;                  // 圆心角
    float radius_ = 0.0f;                 // 圆弧半径，仅圆弧段有效
    float length_ = 0.0f;                 // 段总弧长
    common::Point center_ = {0.0f, 0.0f}; // 圆心，仅圆弧段有效
    float phi0_ = 0.0f;                   // 起点相对圆心的极角，仅圆弧段有效
};

}  // namespace path_tracker

#endif  // PATH_TRACKER_SEGMENT_GEOMETRY_H_
