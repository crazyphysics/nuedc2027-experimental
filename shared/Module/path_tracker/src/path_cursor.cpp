#include "path_tracker/path_cursor.h"

namespace path_tracker
{

const SegmentGeometry& PathCursor::Current() const
{
    return current_;
}

float PathCursor::Offset() const
{
    return offset_;
}

bool PathCursor::HasNext() const
{
    return g_ + 1 < total_segments_;
}

SegmentGeometry PathCursor::Next() const
{
    return BuildSegment(g_ + 1);
}

void PathCursor::NextSegment(float offset)
{
    ++g_;
    current_ = BuildSegment(g_);
    offset_ = offset;
}

void PathCursor::SetOffset(float s)
{
    // 投影结果理论上已在段内，这里钳制是为了防御越界输入
    const float length = current_.Length();
    if (s < 0.0f)
    {
        s = 0.0f;
    }
    if (s > length)
    {
        s = length;
    }
    offset_ = s;
}

void PathCursor::Advance(float ds)
{
    // 逐段消耗 ds；零长度段自然被循环穿过，因此这里不会死循环
    float s = offset_ + ds;
    while (s > current_.Length() && HasNext())
    {
        s -= current_.Length();
        ++g_;
        current_ = BuildSegment(g_);
    }
    // 已是最后一段：超出部分钳制在终点
    if (s > current_.Length())
    {
        s = current_.Length();
    }
    offset_ = s;
}

bool PathCursor::AtEnd() const
{
    return g_ + 1 == total_segments_ && offset_ >= current_.Length();
}

SegmentGeometry PathCursor::BuildSegment(uint64_t g) const
{
    // g = 0：接近段，总是直线
    if (g == 0)
    {
        return SegmentGeometry(approach_start_, segments_[0].start, 0.0f);
    }

    // u 为本次重复内的段序号，取值 [0, L)
    const uint64_t u = (g - 1) % segments_per_loop_;
    const uint64_t n = segment_count_;
    const uint64_t m = n - 1;

    switch (shape_)
    {
    case common::PathShape::SinglePass:
        // 正向段 P_u -> P_{u+1}，使用 P_u 的 angle
        return SegmentGeometry(segments_[u].start, segments_[u + 1].start, segments_[u].angle);

    case common::PathShape::Closed:
        if (u < m)
        {
            return SegmentGeometry(segments_[u].start, segments_[u + 1].start, segments_[u].angle);
        }
        // 闭合段 P_{N-1} -> P_0，使用末点的 angle
        return SegmentGeometry(segments_[n - 1].start, segments_[0].start, segments_[n - 1].angle);

    case common::PathShape::BackTrack:
        if (u < m)
        {
            return SegmentGeometry(segments_[u].start, segments_[u + 1].start, segments_[u].angle);
        }
        // 反向段：从 P_{j+1} 回到 P_j，角度取反。j = 2M-1-u
        {
            const uint64_t j = 2 * m - 1 - u;
            return SegmentGeometry(segments_[j + 1].start, segments_[j].start, -segments_[j].angle);
        }
    }
    return SegmentGeometry(approach_start_, segments_[0].start, 0.0f);
}

uint64_t PathCursor::PathSegmentsPerLoop() const
{
    const uint64_t n = segment_count_;
    // N = 1 时没有路径段，只有接近段
    if (n < 2)
    {
        return 0;
    }

    switch (shape_)
    {
    case common::PathShape::SinglePass:
        return n - 1;
    case common::PathShape::Closed:
        return n;
    case common::PathShape::BackTrack:
        return 2 * (n - 1);
    }
    return 0;
}

uint64_t PathCursor::EffectiveRepetition() const
{
    // SinglePass 总是只走一趟；其余 shape 的 0 视为 1
    if (shape_ == common::PathShape::SinglePass)
    {
        return 1;
    }
    return repetition_ > 0 ? repetition_ : 1;
}

}  // namespace path_tracker
