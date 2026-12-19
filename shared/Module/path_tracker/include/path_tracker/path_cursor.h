#ifndef PATH_TRACKER_PATH_CURSOR_H_
#define PATH_TRACKER_PATH_CURSOR_H_

#include <cstdint>

#include "common/types.h"
#include "path_tracker/segment_geometry.h"

namespace path_tracker
{

// 遍历游标：把"去起点的直线 + 路径各段"统一编号成虚拟段 g。
//   g = 0            接近段：approach_start -> P_0 的直线
//   g >= 1           路径段，q = g - 1 按 shape 映射到实际片段
// 游标只保存对片段数组的指针，拷贝开销很小；
// 求前视点的方式就是拷贝一份游标再 Advance(L_d)，不影响主游标。
class PathCursor
{
public:
    // 要求 path.segments 非空（由 Tracker::Start 保证）
    PathCursor(const common::Path& path, common::Point approach_start)
        : segments_(path.segments.data()),
          approach_start_(approach_start),
          segment_count_(path.segments.size()),
          shape_(path.shape),
          repetition_(path.repetition),
          segments_per_loop_(PathSegmentsPerLoop()),
          total_segments_(1 + EffectiveRepetition() * segments_per_loop_),
          g_(0),
          offset_(0.0f),
          current_(BuildSegment(0))
    {
    }

    // 当前虚拟段的几何
    const SegmentGeometry& Current() const;
    // 当前段内已走过的弧长
    float Offset() const;
    // 是否存在下一段
    bool HasNext() const;
    // 下一段的几何；仅在 HasNext() 为真时调用
    SegmentGeometry Next() const;
    // 前进到下一段，段内进度设为 offset
    void NextSegment(float offset);
    // 设置段内进度，自动钳制到 [0, 当前段长]
    void SetOffset(float s);
    // 沿路径前进 ds 弧长，可跨越多段；到达最后一段末尾后钳制
    void Advance(float ds);
    // 是否已到达整条路径末尾
    bool AtEnd() const;

private:
    SegmentGeometry BuildSegment(uint64_t g) const;
    uint64_t PathSegmentsPerLoop() const;
    uint64_t EffectiveRepetition() const;

    const common::Segment* segments_;  // 指向调用方 Path 的片段数组，生命周期由调用方保证
    common::Point approach_start_;     // 接近段起点（Start 时的位姿位置）
    uint64_t segment_count_;           // 片段数 N
    common::PathShape shape_;
    uint16_t repetition_;
    uint64_t segments_per_loop_;  // 每圈（一次重复）的路径段数 L
    uint64_t total_segments_;     // 虚拟段总数 G = 1 + r·L
    uint64_t g_;                  // 当前虚拟段号
    float offset_;                // 当前段内弧长
    SegmentGeometry current_;     // 当前段几何缓存，避免重复计算
};

}  // namespace path_tracker

#endif  // PATH_TRACKER_PATH_CURSOR_H_
