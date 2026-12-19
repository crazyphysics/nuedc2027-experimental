/**
* @file loader.cpp
* @brief .path 文件解析：识别 v2/v1、校验头部与量化参数、反量化为 common::Path。
*
* 两种版本最终都归纳成同一布局：片段区 -> repetition -> shape。
* 文件中的多字节字段按 v2 头部声明的字节序解释；v1 固定小端。
*/

#include "path_loader/loader.h"

#include <cmath>
#include <cstddef>
#include <cstring>
#include <fstream>
#include <utility>
#include <vector>

namespace path_loader
{

namespace
{

constexpr float kDegToRad = 0.017453292519943295f;  // 文件角度单位为度，共享类型用弧度
// 圆弧角的物理上限，与文件声明的量化满量程无关
constexpr float kAngleLimitDeg = 360.0f;
// v1 默认角度满量程（文件单位为度）
constexpr float kDefaultAngleMaxAbsDeg = 360.0f;
constexpr float kDefaultMaxAbs = 15.0f;  // v1 默认 x/y 满量程（米）
constexpr uint16_t kDefaultFullScale = 32767;
constexpr uint8_t kMagicSize = 4;        // 文件头固定 ASCII "PATH"

// v2 头部布局：magic(4) + byte_order(1) + version(1) + count(2) + 3×量化(7)
constexpr size_t kV2QuantXOffset = 8;
constexpr size_t kV2QuantYOffset = 15;
constexpr size_t kV2QuantAngleOffset = 22;
constexpr size_t kV2QuantEnd = 29;       // 三个 7 字节量化描述结束
constexpr size_t kV2SegmentsOffset = 29;
constexpr size_t kV2FixedSize = 33;      // 头部 + repetition + shape

// 单个字段的量化描述（v2 内嵌，v1 使用默认值）
// 解码：value = raw * max_abs / full_scale
struct Quantization
{
    float max_abs;       // 满量程对应的物理值，> 0 且有限
    uint16_t full_scale; // 满量程对应的整数，> 0
    uint8_t exclusive;   // 1 表示 raw 禁止取到 ±full_scale
};

// 解析出的布局：两种版本统一成"片段区 + repetition + shape"三段
struct Layout
{
    bool big_endian = false;     // 多字节字段的字节序
    uint32_t segment_count = 0;  // 片段（关键点）数量 N
    size_t segments_offset = 0;  // 片段区起始偏移，每段 6 字节
    size_t repetition_offset = 0;
    size_t shape_offset = 0;
    Quantization quant_x = {kDefaultMaxAbs, kDefaultFullScale, 0};
    Quantization quant_y = {kDefaultMaxAbs, kDefaultFullScale, 0};
    Quantization quant_angle = {kDefaultAngleMaxAbsDeg, kDefaultFullScale, 1};
};

// 以下读取函数直接按字节组装，避免依赖对齐；endianness 由调用方给出
uint16_t ReadU16(const uint8_t* data, bool big_endian)
{
    const uint16_t high = data[big_endian ? 0 : 1];
    const uint16_t low = data[big_endian ? 1 : 0];
    return static_cast<uint16_t>((high << 8) | low);
}

// uint16 -> int16 的显式符号扩展，避免依赖实现定义的窄化转换
int16_t ReadI16(const uint8_t* data, bool big_endian)
{
    const uint16_t raw = ReadU16(data, big_endian);
    if (raw <= 0x7FFFu)
    {
        return static_cast<int16_t>(raw);
    }
    return static_cast<int16_t>(static_cast<int32_t>(raw) - 0x10000);
}

// float32 按位读取；用 memcpy 避免严格别名问题
float ReadF32(const uint8_t* data, bool big_endian)
{
    const uint32_t bits =
        big_endian ? (static_cast<uint32_t>(data[0]) << 24) |
                         (static_cast<uint32_t>(data[1]) << 16) |
                         (static_cast<uint32_t>(data[2]) << 8) | static_cast<uint32_t>(data[3])
                   : (static_cast<uint32_t>(data[3]) << 24) |
                         (static_cast<uint32_t>(data[2]) << 16) |
                         (static_cast<uint32_t>(data[1]) << 8) | static_cast<uint32_t>(data[0]);
    float value;
    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

// max_abs 必须是正的有限值，full_scale 必须 > 0，exclusive 只能是 0/1
bool ValidQuantization(const Quantization& quant)
{
    return std::isfinite(quant.max_abs) && quant.max_abs > 0.0f && quant.full_scale > 0 &&
           quant.exclusive <= 1;
}

// exclusive = 1 时，量化值禁止取到 ±full_scale
bool ViolatesExclusive(int16_t raw, const Quantization& quant)
{
    if (quant.exclusive == 0)
    {
        return false;
    }
    const int32_t full = static_cast<int32_t>(quant.full_scale);
    return static_cast<int32_t>(raw) == full || static_cast<int32_t>(raw) == -full;
}

// 反量化：raw * max_abs / full_scale
float Decode(int16_t raw, const Quantization& quant)
{
    return static_cast<float>(raw) * quant.max_abs / static_cast<float>(quant.full_scale);
}

// 两个坐标都由同一量化参数解码，可以直接比较（无需容差）
bool SamePoint(common::Point a, common::Point b)
{
    return a.x == b.x && a.y == b.y;
}

// v2 三个量化描述各 7 字节：float32 max_abs、uint16 full_scale、uint8 exclusive
LoadStatus ParseV2Quantization(const uint8_t* data, size_t size, bool big_endian, Layout* layout)
{
    // 显式保证三个量化描述的读取范围，不依赖调用方的长度等式
    if (size < kV2QuantEnd)
    {
        return LoadStatus::kBadLength;
    }
    const uint8_t* x = data + kV2QuantXOffset;
    const uint8_t* y = data + kV2QuantYOffset;
    const uint8_t* angle = data + kV2QuantAngleOffset;
    layout->quant_x = {ReadF32(x, big_endian), ReadU16(x + 4, big_endian), x[6]};
    layout->quant_y = {ReadF32(y, big_endian), ReadU16(y + 4, big_endian), y[6]};
    layout->quant_angle = {ReadF32(angle, big_endian), ReadU16(angle + 4, big_endian), angle[6]};
    if (!ValidQuantization(layout->quant_x) || !ValidQuantization(layout->quant_y) ||
        !ValidQuantization(layout->quant_angle))
    {
        return LoadStatus::kBadQuantization;
    }
    return LoadStatus::kOk;
}

// 识别版本并填充统一布局：
//   v2 长度 = 33 + 6N，带字节序与量化描述；
//   v1 长度 = 10 + 6N，固定小端、使用默认量化参数。
// 注意 v1 点数在 512–767 时 data[4]/data[5] 可能恰好形似 v2 头部，
// 因此必须结合长度判定（v1 长度 ≡ 4 (mod 6)，v2 长度 ≡ 3 (mod 6)）。
LoadStatus ParseLayout(const uint8_t* data, size_t size, Layout* layout)
{
    static const uint8_t kMagic[kMagicSize] = {'P', 'A', 'T', 'H'};
    if (std::memcmp(data, kMagic, kMagicSize) != 0)
    {
        return LoadStatus::kBadMagic;
    }

    // 先尝试 v2 识别：byte_order ∈ {0,1}、layout_version == 2 且长度吻合
    if (size >= 8 && (data[4] == 0 || data[4] == 1) && data[5] == 2)
    {
        const bool big_endian = data[4] == 1;
        const uint32_t count = ReadU16(data + 6, big_endian);
        // 长度吻合时 size == kV2FixedSize + 6N，已保证 size >= kV2FixedSize
        if (size == kV2FixedSize + 6u * count)
        {
            layout->big_endian = big_endian;
            layout->segment_count = count;
            layout->segments_offset = kV2SegmentsOffset;
            layout->repetition_offset = kV2SegmentsOffset + 6u * count;
            layout->shape_offset = kV2SegmentsOffset + 2u + 6u * count;
            return ParseV2Quantization(data, size, big_endian, layout);
        }
    }

    // 否则按 v1：小端、默认量化参数
    if (size < 10)
    {
        return LoadStatus::kBadLength;
    }
    const uint32_t count = ReadU16(data + 4, false);
    if (size != 10u + 6u * count)
    {
        return LoadStatus::kBadLength;
    }
    layout->big_endian = false;
    layout->segment_count = count;
    layout->segments_offset = 6;
    layout->repetition_offset = 6u + 6u * count;
    layout->shape_offset = 8u + 6u * count;
    return LoadStatus::kOk;
}

// 按布局反量化全部片段并做数据校验；全部通过后才写入 *path
LoadStatus DecodePath(const uint8_t* data, const Layout& layout, common::Path* path)
{
    const size_t count = layout.segment_count;
    if (count == 0)
    {
        return LoadStatus::kNoSegments;
    }

    std::vector<common::Segment> segments;
    segments.reserve(count);
    for (size_t i = 0; i < count; ++i)
    {
        // 每段 6 字节：int16 x、int16 y、int16 angle（各自使用独立量化描述）
        const uint8_t* raw = data + layout.segments_offset + 6 * i;
        const int16_t raw_x = ReadI16(raw, layout.big_endian);
        const int16_t raw_y = ReadI16(raw + 2, layout.big_endian);
        const int16_t raw_angle = ReadI16(raw + 4, layout.big_endian);
        if (ViolatesExclusive(raw_x, layout.quant_x) || ViolatesExclusive(raw_y, layout.quant_y) ||
            ViolatesExclusive(raw_angle, layout.quant_angle))
        {
            return LoadStatus::kBadQuantization;
        }

        const float x = Decode(raw_x, layout.quant_x);
        const float y = Decode(raw_y, layout.quant_y);
        const float angle_deg = Decode(raw_angle, layout.quant_angle);
        // 物理上限：圆弧圆心角必须小于 360°，与量化满量程无关
        if (std::fabs(angle_deg) >= kAngleLimitDeg)
        {
            return LoadStatus::kAngleOutOfRange;
        }
        // 文件里的角度单位是度，共享类型使用弧度
        segments.push_back({{x, y}, angle_deg * kDegToRad});
    }

    const uint16_t shape_raw = ReadU16(data + layout.shape_offset, layout.big_endian);
    if (shape_raw > 2)
    {
        return LoadStatus::kBadShape;
    }
    const common::PathShape shape = static_cast<common::PathShape>(shape_raw);

    // 相邻点重合时圆弧无定义；Closed 还要检查末点与首点
    for (size_t i = 1; i < count; ++i)
    {
        if (SamePoint(segments[i - 1].start, segments[i].start))
        {
            return LoadStatus::kDegeneratePoint;
        }
    }
    if (shape == common::PathShape::Closed && count >= 2 &&
        SamePoint(segments.front().start, segments.back().start))
    {
        return LoadStatus::kDegeneratePoint;
    }

    path->segments = std::move(segments);
    path->repetition = ReadU16(data + layout.repetition_offset, layout.big_endian);
    path->shape = shape;
    return LoadStatus::kOk;
}

}  // namespace

LoadStatus LoadFromMemory(const uint8_t* data, std::size_t size, common::Path* path)
{
    // 只有“确实有数据”时的空指针才算读取失败；空缓冲区归为长度错误
    if (data == nullptr && size > 0)
    {
        return LoadStatus::kReadFailed;
    }
    if (size < 4)
    {
        return LoadStatus::kBadLength;
    }

    Layout layout;
    const LoadStatus status = ParseLayout(data, size, &layout);
    if (status != LoadStatus::kOk)
    {
        return status;
    }
    return DecodePath(data, layout, path);  // 校验全部通过后才写入 *path
}

LoadStatus LoadFromFile(const char* filename, common::Path* path)
{
    std::ifstream file(filename, std::ios::binary);
    if (!file.is_open())
    {
        return LoadStatus::kOpenFailed;
    }

    // 先取文件长度再一次性读入，后续解析与 LoadFromMemory 共用同一份逻辑
    file.seekg(0, std::ios::end);
    const std::streamoff file_size = file.tellg();
    if (file_size < 0)
    {
        return LoadStatus::kReadFailed;
    }
    file.seekg(0, std::ios::beg);

    std::vector<uint8_t> buffer(static_cast<std::size_t>(file_size));
    if (file_size > 0 && !file.read(reinterpret_cast<char*>(buffer.data()), file_size))
    {
        return LoadStatus::kReadFailed;
    }
    return LoadFromMemory(buffer.data(), buffer.size(), path);
}

}  // namespace path_loader
