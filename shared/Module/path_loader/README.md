# path_loader

读取 `.path` 文件并反量化成 `common::Path`，供轨迹跟踪等模块使用。它只依赖 [`src/common/types.h`](../common/types.h)，不包含 path_tracker；两者通过共享类型连接，互不耦合。

## 目录结构

```text
path_loader/
├── CMakeLists.txt
├── README.md
├── definition.md              .path 磁盘格式定义
├── example/heart.path         示例路径（v2）
├── include/path_loader/
│   └── loader.h               LoadStatus 与加载接口
├── src/
│   └── loader.cpp             v2 解析 + v1 兼容
└── test/
    ├── CMakeLists.txt
    ├── test_path_bytes.h      测试用 .path 字节构造器
    ├── test_loader.cpp        格式解析与校验
    └── test_loader_tracker.cpp  Load → Tracker 集成
```

## 文件格式摘要

完整定义见 [definition.md](definition.md)。

- 当前版本 **v2**，magic 为 `PATH`，文件长度 `33 + 6N`。
- v2 头部含 `byte_order`（0 小端 / 1 大端）、`layout_version = 2`、`segment_count`，以及 x/y/angle 三个 7 字节量化描述。
- 旧版本 **v1**（长度 `10 + 6N`，小端）也可读取，量化参数使用默认值（x/y：15.0、32767、0；angle：360.0、32767、1）。
- 每段 6 字节：int16 `x`、int16 `y`、int16 `angle`，分别按各自量化描述反量化。
- **angle 在文件中单位是度，加载后转换为弧度**写入 `common::Segment::angle`。
- 校验：magic、长度/版本、量化参数、量化值是否违反 `exclusive` 约束、shape ∈ {0,1,2}、点数 ≥ 1、相邻点不重合（Closed 还检查末点与首点）、`|angle| < 360°`。

## API

```cpp
#include "path_loader/loader.h"

common::Path path;
const path_loader::LoadStatus status = path_loader::LoadFromFile("route.path", &path);
if (status != path_loader::LoadStatus::kOk)
{
    // 按 LoadStatus 处理
}
```

| 接口 | 说明 |
|---|---|
| `LoadFromFile(filename, path)` | 读文件；打开/读取失败返回对应状态 |
| `LoadFromMemory(data, size, path)` | 从内存缓冲区解析，便于测试或无文件系统环境 |

`LoadStatus`：`kOk`、`kOpenFailed`、`kReadFailed`、`kBadMagic`、`kBadLength`、`kBadQuantization`、`kBadShape`、`kNoSegments`、`kDegeneratePoint`、`kAngleOutOfRange`。

失败时 `*path` 不保证有效；实现会先完成全部解析与校验，成功后才写入。

## 与 path_tracker 配合使用

path_loader 不包含 path_tracker 头文件，只产出 `common::Path`；path_tracker 的 `Tracker::Start` 正好接受它：

```cpp
#include "common/types.h"
#include "path_loader/loader.h"
#include "path_tracker/tracker.h"

common::Path path;
if (path_loader::LoadFromFile("route.path", &path) != path_loader::LoadStatus::kOk)
{
    return;
}

path_tracker::Tracker tracker;
const common::Pose pose = {px, py, yaw};
if (!tracker.Start(path, pose))
{
    // 空路径
}

// 每个控制周期
const float kappa = tracker.Update(pose, lookahead_distance);
```

约束：`Start` 之后必须保持 `path` 对象存活，且不要增删 `segments` 或让 `path` 重新赋值——游标只保存片段指针。

## 构建与测试

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build -j4
ctest --test-dir build --output-on-failure
```

- 单测覆盖：示例 `heart.path`、手工 v2（含大端）、v1、坏 magic/长度/量化/shape、空路径、相邻点重合、角度越界。
- 集成测试把 path_tracker 作为子目录加入并链接，验证加载结果可直接驱动 `Tracker`。
- 关闭测试：`-DPATH_LOADER_BUILD_TESTS=OFF`（此时不依赖 GoogleTest）。

## 已知限制

- v1 文件只使用默认量化参数；定义中提到的 `format.json` 自定义参数暂不支持。
- `repetition` 原样透传（v2 规范为 1–65535）；path_tracker 会把 0 视为 1。
- 加载器在初始化阶段允许一次堆分配（`std::vector`）；运行期 `Tracker::Update` 仍然零分配。
