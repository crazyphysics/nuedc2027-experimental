# 任务：MIDI / 音乐播放

## 目标与完成判定

- 基于无源蜂鸣器的非阻塞 MIDI 播放器：音符/时值定义、播放队列、1 ms 状态机。
- 完成判定：源文件编译通过；在 BSP/Robot 中实例化后能按 1 ms 节拍播放乐谱。

## 文件所有权

- 可修改：`User/Device/dev_midi.h/.cpp`、`User/Device/dev_music.h/.cpp`、
  `../shared/Algorithm/alg_queue.h`、`alg_regular.h/.cpp`。
- 只读依赖：`User/Driver/drv_buzzer.h`、`User/Driver/drv_irq.h`、
  `../shared/Algorithm/alg_math.h`。

## 当前进度

- 已完成：
  - `dev_music.h/.cpp`：音高、时值、音符事件、频率/拍数换算、测试乐谱数组。
  - `dev_midi.h/.cpp`：`dev::Midi` 播放器与 1 ms 状态机；线程安全使用 `drv::IrqGuard`。
  - `alg_queue.h`：`alg::StaticQueue<T, Capacity>` 固定容量环形队列（header-only）。
  - `alg_regular.h/.cpp`：插值规划器（当前无调用者，仅加入编译）。
  - `CMakeLists.txt`：加入 `dev_music.cpp`、`dev_midi.cpp`、`alg_regular.cpp`，编译通过。
- 进行中：无。
- 未开始：BSP/Robot 中创建 `dev::Midi` 并调用 `Timer1msCalculateCallback()`。

## 已修改文件清单（git，均未跟踪）

- `User/Device/dev_midi.h`：新增；引入 `drv_irq.h`，删除类内局部 `IrqGuard`。
- `User/Device/dev_midi.cpp`：新增；`Math_Clamp` → `alg::MathClamp`，`IrqGuard` → `drv::IrqGuard`。
- `User/Device/dev_music.h/.cpp`：新增。
- `../shared/Algorithm/alg_queue.h`：新增，header-only。
- `../shared/Algorithm/alg_regular.h/.cpp`：新增，`alg_regular.cpp` 已加入编译。
- `CMakeLists.txt`：`target_sources` 增加上述三个 `.cpp`（已提交文件上的未提交修改）。

## 关键接口

```cpp
// dev_midi.h
explicit Midi(drv::BuzzerPassive &buzzer);
void Init(uint16_t beat);
void SetBeat(float beat);
void PlayEventNow(const MusicNoteEvent &event);
bool AddEvent(const MusicNoteEvent &event);
uint8_t AddEvents(const MusicNoteEvent *event, uint8_t len);
void Stop();
void Pause();
void Resume();
void SetArticulationGapMs(uint16_t gap_ms);
void Timer1msCalculateCallback();
```

## 关键决策

- 播放非阻塞：所有入队接口只操作内存，发声/计时由 1 ms 状态机推进。
- 队列与播放状态由主循环写、中断读，写入侧统一套 `drv::IrqGuard`。
- 限幅使用 `alg::MathClamp`，与算法层统一。
- `alg_regular.cpp` 保留在正式构建中，但当前无调用者。

## 已否决方案

- `dev_midi` 保留自己的 `IrqGuard`：与 `drv` 层重复，改为复用 `drv::IrqGuard`。
- 使用 `Math_Clamp`：现有算法层只有 `alg::MathClamp`，改为后者。

## 未解决问题

- `dev::Midi` 尚未实例化，BSP 中只有 `drv::BuzzerPassive buzzer`，没有播放器对象。
- 1 ms 状态机没有调用点。
- `alg_regular` 无调用者，是否需要保留在构建中 [待确认]。
- 本批文件与 CMake 改动尚未提交。

## 下一步

1. 在 BSP 中创建 `dev::Midi midi(buzzer);`，或由 Robot 持有，并在 1 ms 回调里调用
   `midi.Timer1msCalculateCallback()`。
2. 决定是否在 `BspInit()` 中调用 `midi.Init(120)`。
3. 用 `music::g_music_event_test` 等数组验证发声。
4. 按分层提交本批改动。

## 验证方法

```bash
cmake --preset tiarmclang && cmake --build build
```

预期：`dev_music.cpp`、`dev_midi.cpp`、`alg_regular.cpp` 编译通过并链接。
实例化后，向 `Midi::AddEvents()` 塞入测试乐谱，蜂鸣器应按 BPM 播放。
