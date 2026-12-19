#ifndef PATH_LOADER_LOADER_H_
#define PATH_LOADER_LOADER_H_

#include <cstddef>
#include <cstdint>

#include "common/types.h"

namespace path_loader
{

/**
 * @brief .path 文件读取结果
 *
 * 失败时输出参数 *path 不保证有效；实现会先完成全部解析与校验，成功后才写入。
 */
enum class LoadStatus
{
    kOk,                // 成功
    kOpenFailed,        // 文件打不开
    kReadFailed,        // 文件读取失败，或有数据需求时传入了空指针
    kBadMagic,          // 前 4 字节不是 "PATH"
    kBadLength,         // 文件长度与头部声明不符，或版本无法识别
    kBadQuantization,   // v2 量化描述非法，或量化值违反 exclusive 约束
    kBadShape,          // shape 不在 {0,1,2}
    kNoSegments,        // 片段数为 0
    kDegeneratePoint,   // 相邻点（Closed 含末点与首点）重合
    kAngleOutOfRange    // |angle| >= 360°
};

/**
 * @brief 从 .path 文件读取（v2，兼容 v1）
 *
 * @param filename 文件路径
 * @param path     输出；调用方负责其生命周期
 */
LoadStatus LoadFromFile(const char* filename, common::Path* path);

/**
 * @brief 从内存缓冲区读取
 *
 * 便于测试与无文件系统环境。data 仅在 size > 0 时必须非空。
 *
 * @param data 文件字节
 * @param size 字节数
 * @param path 输出；调用方负责其生命周期
 */
LoadStatus LoadFromMemory(const uint8_t* data, std::size_t size, common::Path* path);

}  // namespace path_loader

#endif  // PATH_LOADER_LOADER_H_
