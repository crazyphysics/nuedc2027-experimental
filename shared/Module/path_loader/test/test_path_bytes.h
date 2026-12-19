#ifndef PATH_LOADER_TEST_PATH_BYTES_H_
#define PATH_LOADER_TEST_PATH_BYTES_H_

/**
* @file test_path_bytes.h
* @brief 测试用 .path 字节构造器（与 definition.md 的量化规则一致）。
*
* 提供追加基本类型与直接生成 v2/v1 整文件的能力，便于构造正常与异常样本。
*/

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

// 一段测试路径的"物理值"：坐标（米）与圆心角（度）
struct SegmentSpec
{
    float x;
    float y;
    float angle_deg;
};

// 按指定字节序追加 uint16
inline void AppendU16(std::vector<uint8_t>* out, uint16_t value, bool big_endian)
{
    if (big_endian)
    {
        out->push_back(static_cast<uint8_t>(value >> 8));
        out->push_back(static_cast<uint8_t>(value & 0xFFu));
    }
    else
    {
        out->push_back(static_cast<uint8_t>(value & 0xFFu));
        out->push_back(static_cast<uint8_t>(value >> 8));
    }
}

// 追加 int16（按位写入，保留补码表示）
inline void AppendI16(std::vector<uint8_t>* out, int16_t value, bool big_endian)
{
    AppendU16(out, static_cast<uint16_t>(value), big_endian);
}

// 按指定字节序追加 float32（先取位模式，再逐字节写入）
inline void AppendF32(std::vector<uint8_t>* out, float value, bool big_endian)
{
    uint32_t bits = 0;
    std::memcpy(&bits, &value, sizeof(bits));
    if (big_endian)
    {
        out->push_back(static_cast<uint8_t>(bits >> 24));
        out->push_back(static_cast<uint8_t>(bits >> 16));
        out->push_back(static_cast<uint8_t>(bits >> 8));
        out->push_back(static_cast<uint8_t>(bits));
    }
    else
    {
        out->push_back(static_cast<uint8_t>(bits));
        out->push_back(static_cast<uint8_t>(bits >> 8));
        out->push_back(static_cast<uint8_t>(bits >> 16));
        out->push_back(static_cast<uint8_t>(bits >> 24));
    }
}

// 追加 4 字节 magic "PATH"
inline void AppendMagic(std::vector<uint8_t>* out)
{
    out->push_back('P');
    out->push_back('A');
    out->push_back('T');
    out->push_back('H');
}

// 按量化规则把物理值编码成 int16；exclusive 时钳制到 ±(full_scale-1)
inline int16_t Quantize(float value, float max_abs, uint16_t full_scale, bool exclusive)
{
    const long scaled = std::lround(value * static_cast<float>(full_scale) / max_abs);
    const long limit =
        exclusive ? static_cast<long>(full_scale) - 1 : static_cast<long>(full_scale);
    return static_cast<int16_t>(std::clamp(scaled, -limit, limit));
}

// 追加一份 7 字节量化描述：float32 max_abs + uint16 full_scale + uint8 exclusive
inline void AppendQuant(std::vector<uint8_t>* out, float max_abs, uint16_t full_scale,
                        uint8_t exclusive, bool big_endian)
{
    AppendF32(out, max_abs, big_endian);
    AppendU16(out, full_scale, big_endian);
    out->push_back(exclusive);
}

// 生成 v2 文件：头部 + 三个量化描述 + 每段 6 字节 + repetition + shape。
// 默认 x/y 满量程 15 m、angle 满量程 360°（exclusive=1）。
inline std::vector<uint8_t> MakeV2(const std::vector<SegmentSpec>& segments, uint16_t repetition,
                                   uint16_t shape, bool big_endian = false,
                                   float angle_max_abs = 360.0f, uint16_t angle_full_scale = 32767,
                                   uint8_t angle_exclusive = 1)
{
    constexpr float kMaxAbsXY = 15.0f;
    constexpr uint16_t kFullScaleXY = 32767;

    std::vector<uint8_t> out;
    AppendMagic(&out);
    out.push_back(big_endian ? 1 : 0);
    out.push_back(2);
    AppendU16(&out, static_cast<uint16_t>(segments.size()), big_endian);
    AppendQuant(&out, kMaxAbsXY, kFullScaleXY, 0, big_endian);
    AppendQuant(&out, kMaxAbsXY, kFullScaleXY, 0, big_endian);
    AppendQuant(&out, angle_max_abs, angle_full_scale, angle_exclusive, big_endian);
    for (const SegmentSpec& segment : segments)
    {
        AppendI16(&out, Quantize(segment.x, kMaxAbsXY, kFullScaleXY, false), big_endian);
        AppendI16(&out, Quantize(segment.y, kMaxAbsXY, kFullScaleXY, false), big_endian);
        AppendI16(&out, Quantize(segment.angle_deg, angle_max_abs, angle_full_scale,
                                 angle_exclusive != 0),
                  big_endian);
    }
    AppendU16(&out, repetition, big_endian);
    AppendU16(&out, shape, big_endian);
    return out;
}

// 生成 v1 文件：小端 + 默认量化参数
inline std::vector<uint8_t> MakeV1(const std::vector<SegmentSpec>& segments, uint16_t repetition,
                                   uint16_t shape)
{
    std::vector<uint8_t> out;
    AppendMagic(&out);
    AppendU16(&out, static_cast<uint16_t>(segments.size()), false);
    for (const SegmentSpec& segment : segments)
    {
        AppendI16(&out, Quantize(segment.x, 15.0f, 32767, false), false);
        AppendI16(&out, Quantize(segment.y, 15.0f, 32767, false), false);
        AppendI16(&out, Quantize(segment.angle_deg, 360.0f, 32767, true), false);
    }
    AppendU16(&out, repetition, false);
    AppendU16(&out, shape, false);
    return out;
}

#endif  // PATH_LOADER_TEST_PATH_BYTES_H_
