/**
* @file test_loader.cpp
* @brief .path 解析单元测试：v2/v1 解码、字节序、量化与全部校验分支。
*
* 用 test_path_bytes.h 现场构造字节流，不依赖外部文件（heart.path 用例除外）。
* 坐标/角度容差取 1e-3：默认量化步长约 0.000458 m 与 0.011°，远小于该值。
*/

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include "path_loader/loader.h"
#include "test_path_bytes.h"

namespace
{

using path_loader::LoadStatus;

constexpr float kPi = 3.14159265358979323846f;
constexpr float kAngleTolerance = 1e-3f;
constexpr float kPositionTolerance = 1e-3f;

// 统一走内存接口，避免测试依赖临时文件
LoadStatus Load(const std::vector<uint8_t>& data, common::Path* path)
{
    return path_loader::LoadFromMemory(data.data(), data.size(), path);
}

}  // namespace

// 仓库自带的 heart.path（v2、8 点、Closed）：验证真实文件能完整解析
TEST(PathLoaderTest, LoadsHeartExample)
{
    common::Path path;
    const LoadStatus status = path_loader::LoadFromFile(PATH_LOADER_EXAMPLE_FILE, &path);
    ASSERT_EQ(status, LoadStatus::kOk);
    EXPECT_EQ(path.segments.size(), 8u);
    EXPECT_EQ(path.shape, common::PathShape::Closed);
    EXPECT_EQ(path.repetition, 1u);
    for (const common::Segment& segment : path.segments)
    {
        EXPECT_TRUE(std::isfinite(segment.start.x));
        EXPECT_TRUE(std::isfinite(segment.start.y));
        EXPECT_TRUE(std::isfinite(segment.angle));
    }
}

// v2 字段还原：坐标、角度（度->弧度）、repetition、shape 都应正确
TEST(PathLoaderTest, DecodesV2Fields)
{
    const std::vector<SegmentSpec> segments = {{0.0f, 0.0f, 90.0f},
                                               {2.0f, 0.0f, -45.0f},
                                               {2.0f, 2.0f, 180.0f}};
    const std::vector<uint8_t> data = MakeV2(segments, 2, 2);

    common::Path path;
    ASSERT_EQ(Load(data, &path), LoadStatus::kOk);
    ASSERT_EQ(path.segments.size(), 3u);
    EXPECT_EQ(path.shape, common::PathShape::Closed);
    EXPECT_EQ(path.repetition, 2u);

    for (size_t i = 0; i < segments.size(); ++i)
    {
        EXPECT_NEAR(path.segments[i].start.x, segments[i].x, kPositionTolerance);
        EXPECT_NEAR(path.segments[i].start.y, segments[i].y, kPositionTolerance);
        EXPECT_NEAR(path.segments[i].angle, segments[i].angle_deg * kPi / 180.0f, kAngleTolerance);
    }
}

// 大端 v2：所有多字节字段（含 float32 量化参数）都应正确翻转
TEST(PathLoaderTest, DecodesBigEndianV2)
{
    const std::vector<SegmentSpec> segments = {{1.0f, -2.0f, 30.0f}, {3.0f, 4.0f, 0.0f}};
    const std::vector<uint8_t> data = MakeV2(segments, 3, 1, true);

    common::Path path;
    ASSERT_EQ(Load(data, &path), LoadStatus::kOk);
    ASSERT_EQ(path.segments.size(), 2u);
    EXPECT_EQ(path.shape, common::PathShape::BackTrack);
    EXPECT_EQ(path.repetition, 3u);
    EXPECT_NEAR(path.segments[0].start.x, 1.0f, kPositionTolerance);
    EXPECT_NEAR(path.segments[0].start.y, -2.0f, kPositionTolerance);
    EXPECT_NEAR(path.segments[0].angle, 30.0f * kPi / 180.0f, kAngleTolerance);
}

// v1：小端、默认量化参数；验证旧格式仍可读取
TEST(PathLoaderTest, DecodesV1)
{
    const std::vector<SegmentSpec> segments = {{0.0f, 0.0f, 0.0f}, {2.0f, 0.0f, 0.0f}};
    const std::vector<uint8_t> data = MakeV1(segments, 1, 0);

    common::Path path;
    ASSERT_EQ(Load(data, &path), LoadStatus::kOk);
    ASSERT_EQ(path.segments.size(), 2u);
    EXPECT_EQ(path.shape, common::PathShape::SinglePass);
    EXPECT_EQ(path.repetition, 1u);
    EXPECT_NEAR(path.segments[1].start.x, 2.0f, kPositionTolerance);
}

// magic 不是 "PATH" 时应直接拒绝
TEST(PathLoaderTest, RejectsBadMagic)
{
    std::vector<uint8_t> data = MakeV2({{0.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}}, 1, 0);
    data[0] = 'X';

    common::Path path;
    EXPECT_EQ(Load(data, &path), LoadStatus::kBadMagic);
}

// 截断一个字节后长度不再满足 33+6N，也不满足 v1 的 10+6N
TEST(PathLoaderTest, RejectsBadLength)
{
    std::vector<uint8_t> data = MakeV2({{0.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}}, 1, 0);
    data.pop_back();

    common::Path path;
    EXPECT_EQ(Load(data, &path), LoadStatus::kBadLength);
}

// 三个量化描述各自的非法值：max_abs=0、full_scale=0、exclusive=2
TEST(PathLoaderTest, RejectsBadQuantization)
{
    const std::vector<uint8_t> valid = MakeV2({{0.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}}, 1, 0);

    {
        std::vector<uint8_t> data = valid;
        std::fill(data.begin() + 8, data.begin() + 12, 0);  // max_abs = 0
        common::Path path;
        EXPECT_EQ(Load(data, &path), LoadStatus::kBadQuantization);
    }
    {
        std::vector<uint8_t> data = valid;
        std::fill(data.begin() + 12, data.begin() + 14, 0);  // full_scale = 0
        common::Path path;
        EXPECT_EQ(Load(data, &path), LoadStatus::kBadQuantization);
    }
    {
        std::vector<uint8_t> data = valid;
        data[14] = 2;  // exclusive 非 0/1
        common::Path path;
        EXPECT_EQ(Load(data, &path), LoadStatus::kBadQuantization);
    }
}

// shape 只允许 0/1/2
TEST(PathLoaderTest, RejectsBadShape)
{
    const std::vector<uint8_t> data =
        MakeV2({{0.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}}, 1, 3);

    common::Path path;
    EXPECT_EQ(Load(data, &path), LoadStatus::kBadShape);
}

// 片段数 0 没有几何意义，应拒绝
TEST(PathLoaderTest, RejectsNoSegments)
{
    const std::vector<uint8_t> data = MakeV2({}, 1, 0);

    common::Path path;
    EXPECT_EQ(Load(data, &path), LoadStatus::kNoSegments);
}

// 相邻点重合时圆弧无定义
TEST(PathLoaderTest, RejectsDegenerateAdjacentPoints)
{
    const std::vector<uint8_t> data = MakeV2({{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}}, 1, 0);

    common::Path path;
    EXPECT_EQ(Load(data, &path), LoadStatus::kDegeneratePoint);
}

// Closed 还要检查末点与首点：这里末点等于首点（非相邻）也应拒绝
TEST(PathLoaderTest, RejectsClosedDuplicateEndpoints)
{
    const std::vector<uint8_t> data =
        MakeV2({{0.0f, 0.0f, 0.0f}, {2.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}}, 1, 2);

    common::Path path;
    EXPECT_EQ(Load(data, &path), LoadStatus::kDegeneratePoint);
}

// 物理上限：|angle| >= 360° 非法，与量化满量程无关
TEST(PathLoaderTest, RejectsAngleOutOfRange)
{
    // angle 满量程 360°，exclusive = 0 时可以取到恰好 360°
    const std::vector<uint8_t> data =
        MakeV2({{0.0f, 0.0f, 360.0f}, {1.0f, 0.0f, 0.0f}}, 1, 0, false, 360.0f, 32767, 0);

    common::Path path;
    EXPECT_EQ(Load(data, &path), LoadStatus::kAngleOutOfRange);
}

// 空指针语义：size>0 视为读取失败；size=0 视为长度错误
TEST(PathLoaderTest, RejectsNullBuffer)
{
    common::Path path;
    EXPECT_EQ(path_loader::LoadFromMemory(nullptr, 10, &path), LoadStatus::kReadFailed);
    EXPECT_EQ(path_loader::LoadFromMemory(nullptr, 0, &path), LoadStatus::kBadLength);
}

// exclusive=1 的字段出现 raw=±full_scale 属于非法量化值，应在解码阶段拒绝
TEST(PathLoaderTest, RejectsExclusiveViolation)
{
    std::vector<uint8_t> data = MakeV2({{0.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}}, 1, 0);
    // 第一段 angle 位于 29 + 4，小端写成 0x7FFF（= +full_scale，exclusive=1 禁止）
    data[33] = 0xFF;
    data[34] = 0x7F;

    common::Path path;
    EXPECT_EQ(Load(data, &path), LoadStatus::kBadQuantization);
}
