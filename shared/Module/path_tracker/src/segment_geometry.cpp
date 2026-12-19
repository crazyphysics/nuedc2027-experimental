#include "path_tracker/segment_geometry.h"

#include <algorithm>
#include <cmath>

namespace path_tracker
{

namespace
{

constexpr float kTwoPi = 6.283185307179586f;

float Sign(float value)
{
    return value > 0.0f ? 1.0f : -1.0f;
}

}  // namespace

SegmentGeometry::SegmentGeometry(common::Point start, common::Point end, float theta)
    : start_(start), end_(end), theta_(theta)
{
    const float dx = end.x - start.x;
    const float dy = end.y - start.y;
    chord_ = std::sqrt(dx * dx + dy * dy);

    // 三种情形：起终点重合（零长度段）、近直线、圆弧
    if (chord_ < kMinChord)
    {
        type_ = Type::kZeroLength;
        length_ = 0.0f;
        return;
    }
    if (std::fabs(theta) < kAngleEpsilon)
    {
        type_ = Type::kLine;
        length_ = chord_;
        return;
    }

    // 圆弧：由弦长与圆心角反推半径，长度取 R|θ|
    type_ = Type::kArc;
    const float half = 0.5f * std::fabs(theta);
    radius_ = chord_ / (2.0f * std::sin(half));
    length_ = radius_ * std::fabs(theta);

    // 圆心在弦的垂直平分线上：C = M + sgn(θ)·R·cos(|θ|/2)·n，
    // n 为弦方向的左法向。|θ| > π 时 cos 为负，圆心自动翻到另一侧，无需特判。
    const common::Point mid = {0.5f * (start.x + end.x), 0.5f * (start.y + end.y)};
    const common::Point normal = {-dy / chord_, dx / chord_};
    const float offset = Sign(theta) * radius_ * std::cos(half);
    center_ = {mid.x + offset * normal.x, mid.y + offset * normal.y};
    phi0_ = std::atan2(start.y - center_.y, start.x - center_.x);
}

float SegmentGeometry::Length() const
{
    return length_;
}

common::Point SegmentGeometry::PointAt(float s) const
{
    // 调用方可以传入越界的弧长，这里统一钳制
    if (s < 0.0f)
    {
        s = 0.0f;
    }
    if (s > length_)
    {
        s = length_;
    }

    switch (type_)
    {
    case Type::kZeroLength:
        return start_;
    case Type::kLine:
    {
        const float t = s / chord_;
        return {start_.x + t * (end_.x - start_.x), start_.y + t * (end_.y - start_.y)};
    }
    case Type::kArc:
    {
        // 从起点极角出发，沿 sgn(θ) 方向转过 s/R 弧度
        const float phi = phi0_ + Sign(theta_) * s / radius_;
        return {center_.x + radius_ * std::cos(phi), center_.y + radius_ * std::sin(phi)};
    }
    }
    return start_;
}

Projection SegmentGeometry::Project(common::Point p) const
{
    if (type_ == Type::kZeroLength)
    {
        const float dx = p.x - start_.x;
        const float dy = p.y - start_.y;
        return {0.0f, dx * dx + dy * dy};
    }

    float s = 0.0f;
    if (type_ == Type::kLine)
    {
        // 参数 t 为 p 在弦方向上的投影比例，钳制到 [0,1]
        const float dx = end_.x - start_.x;
        const float dy = end_.y - start_.y;
        float t = ((p.x - start_.x) * dx + (p.y - start_.y) * dy) / (chord_ * chord_);
        t = std::clamp(t, 0.0f, 1.0f);
        s = t * length_;
    }
    else
    {
        // 圆弧：先求 p 相对起点的角距 a，并归一化到 [0, 2π)，
        // 再与 |θ| 比较。不能直接用 atan2 的 (-π, π] 结果，否则大圆心角会判错。
        const float abs_theta = std::fabs(theta_);
        float a = (std::atan2(p.y - center_.y, p.x - center_.x) - phi0_) * Sign(theta_);
        a = std::fmod(a, kTwoPi);
        if (a < 0.0f)
        {
            a += kTwoPi;
        }

        if (a <= abs_theta)
        {
            s = (a / abs_theta) * length_;
        }
        else if (a - abs_theta < kTwoPi - a)
        {
            // 离终点更近
            s = length_;
        }
        else
        {
            // 离起点更近
            s = 0.0f;
        }
    }

    // 距离统一按最近点计算；t=1 时 s 严格等于 Length()，供终点判据使用
    const common::Point nearest = PointAt(s);
    const float dx = p.x - nearest.x;
    const float dy = p.y - nearest.y;
    return {s, dx * dx + dy * dy};
}

}  // namespace path_tracker
