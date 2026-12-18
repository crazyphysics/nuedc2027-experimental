/**
* @file dev_midi.h
* @author lyh
* @date 2026-10-17
* @brief 基于无源蜂鸣器的简易 MIDI 播放器
*/
#ifndef DEV_MIDI_H
#define DEV_MIDI_H

#include "drv_buzzer.h"
#include "drv_irq.h"
#include "dev_music.h"
#include "alg_queue.h"

namespace dev
{
//

/**
 * @brief 基于无源蜂鸣器的简易版 MIDI 播放器
 *
 * 播放单个音符和播放一段乐谱都是往里塞 MusicNoteEvent, 差别只是塞一个还是塞一串。
 * 播放本身不阻塞: 所有接口都只做 O(1) 的内存操作, 发声、计时、换音符全部由
 * Timer1msCalculateCallback() 里的状态机在 1ms 中断里推进。
 *
 * 用法:
 *      midi.Init(120);                                 // 120 BPM, 四分音符 = 1 拍
 *      midi.SetArticulationGapMs(10);                  // 音符之间留 10ms 静音
 *      midi.AddEvents(score, sizeof(score));           // 整段乐谱丢进缓冲, 立刻开始放
 *      midi.AddEvent({MusicNote::kC4, MusicNoteValue::kQuarter});    // 单音
 *      midi.PlayEventNow({MusicNote::kC4, MusicNoteValue::kEighth}); // 打断当前, 立刻放
 *
 * 三件需要知道的事:
 *
 * 1. 不阻塞。除了 Init() 里那点赋值, 没有任何接口会等时间, 塞完就返回。
 *
 * 2. 线程安全靠关中断。event_queue_ 和播放状态由主循环侧(AddEvent 等)写入、
 *    由 1ms 中断侧读取, 所以所有会写它们的公开接口内部都套了一小段关中断的
 *    临界区; Timer1msCalculateCallback() 自己跑在中断里, 不再重复关。
 *
 * 3. 没有音量。无源蜂鸣器的占空比在驱动里恒为 50%, 硬件上就没有音量这一维,
 *    所以这里不提供任何音量/力度接口, MusicNoteEvent 里也没有力度字段,
 *    外部 MIDI 文件里的 velocity 一律忽略。
 *
 * 状态转移图(驱动它的是一拍一次的 1ms 节拍, 只有 PlayEventNow / Stop / Pause /
 * Resume 是由外部调用直接触发的):
 *
 * ```mermaid
 * stateDiagram-v2
 *     [*] --> Idle
 *
 *     Idle --> PlayNote: 队列非空且下一个是音符
 *     Idle --> Rest: 队列非空且下一个是休止符
 *
 *     PlayNote --> Rest: 时值走完 且 队非空 且 下一个是休止符或要留间隔
 *     PlayNote --> PlayNote: 时值走完 且 队非空 且 下一个是音符且不留间隔
 *     PlayNote --> Idle: 时值走完 且 队空
 *
 *     Rest --> PlayNote: 静音走完 且 队非空且下一个是音符
 *     Rest --> Rest: 静音走完 且 队非空且下一个是休止符
 *     Rest --> Idle: 静音走完 且 队空
 *
 *     PlayNote --> Paused: Pause
 *     Rest --> Paused: Pause
 *     Paused --> PlayNote: Resume 且 暂停前在出声
 *     Paused --> Rest: Resume 且 暂停前在静音
 *
 *     PlayNote --> Idle: Stop
 *     Rest --> Idle: Stop
 *     Paused --> Idle: Stop
 *
 *     Idle --> PlayNote: PlayEventNow 且 事件是音符
 *     Idle --> Rest: PlayEventNow 且 事件是休止符
 *     PlayNote --> PlayNote: PlayEventNow 且 事件是音符
 *     PlayNote --> Rest: PlayEventNow 且 事件是休止符
 *     Rest --> PlayNote: PlayEventNow 且 事件是音符
 *     Rest --> Rest: PlayEventNow 且 事件是休止符
 *     Paused --> PlayNote: PlayEventNow 且 事件是音符
 *     Paused --> Rest: PlayEventNow 且 事件是休止符
 *
 *     note right of Rest
 *         Rest 是"静音倒计时"这一个状态,
 *         休止符和音符之间的间隔都走它,
 *         反正两者行为完全一样:
 *         蜂鸣器不响, 时间走完就去取下一个事件
 *     end note
 *
 *     note left of Paused
 *         Paused 冻结 remain_ms_,
 *         蜂鸣器不响但队列不动,
 *         Resume 回到暂停前那个状态
 *     end note
 * ```
 */
class Midi
{
public:
    //
    // 上电默认速度(BPM), 四分音符 = 1 拍
    static constexpr uint16_t kDefaultBpm = 120;

    // 速度的可调范围(BPM)
    static constexpr float kMinBpm = 20.0f;
    static constexpr float kMaxBpm = 400.0f;

    // 音符之间的默认间隔(ms), 详见 SetArticulationGapMs()
    static constexpr uint16_t kDefaultArticulationGapMs = 10;

    // 播放器状态, 转移关系见类注释里的状态图
    enum class Status : uint8_t
    {
        kIdle,      // 空转, 没有待播事件, 蜂鸣器不响
        kPlayNote,  // 正在出声, 倒计时剩余时值
        kRest,      // 静音倒计时: 休止符, 或者两个音符之间的间隔
        kPaused,    // 暂停, 倒计时冻结, 蜂鸣器不响
    };

    explicit Midi(drv::BuzzerPassive &buzzer)
        : buzzer_(&buzzer)
    {
    }

    Midi() = delete;
    Midi(const Midi &) = delete;
    Midi &operator=(const Midi &) = delete;

    /**
     * @brief 初始化: 设速度, 清队列, 回到空闲
     * @param beat 速度, BPM(每分钟拍数), 四分音符 = 1 拍
     * @note  蜂鸣器本身的 Init() 由 BSP 负责, 这里只管播放状态
     */
    void Init(uint16_t beat);

    /**
     * @brief 改速度
     * @param beat 速度, BPM, 超出范围会被限幅
     * @note  只影响之后开始播放的音符, 正在响的那个按老速度放完,
     *        免得每次改速度都把当前音符切一刀
     */
    void SetBeat(float beat);

    float GetBeat() const { return bpm_; }

    //
    // 打断当前立刻播放, 顺便清空缓冲区
    void PlayEventNow(const MusicNoteEvent &event);
    // 加到缓冲区末尾; 队满返回 false, 事件被丢弃
    bool AddEvent(const MusicNoteEvent &event);
    // 批量加到缓冲区末尾; 返回真正入队的个数, 放不下的自动丢掉
    uint8_t AddEvents(const MusicNoteEvent *event, uint8_t len);
    // 停止所有声音, 并清空缓冲区
    void Stop();
    // 暂停, 可恢复
    void Pause();
    // 继续播放
    void Resume();

    /**
     * @brief 设置音符之间的静音间隔
     * @param gap_ms 间隔(ms), 0 表示连奏
     *
     * 不留间隔的话, 两个同音高的音符会连成一整片方波, 听起来就是一整个长音,
     * 分不出是两拍。默认 10ms, 人耳基本听不出来, 但足够把两个音切开。
     */
    void SetArticulationGapMs(uint16_t gap_ms);
    uint16_t GetArticulationGapMs() const { return articulation_gap_ms_; }

    //
    // 下面几个查询读的都是单个机器字, 在主循环里直接读, 不用关中断
    Status GetStatus() const { return status_; }
    // 有没有东西在放(包括正在走休止符)
    bool IsPlaying() const
    {
        return status_ == Status::kPlayNote || status_ == Status::kRest;
    }
    // 蜂鸣器当前是不是真的在响
    bool IsSounding() const { return buzzer_->IsOn(); }
    // 缓冲区里还有多少个事件没放
    size_t GetQueueSize() const { return event_queue_.size(); }
    void ClearQueue();

    /**
     * @brief 状态机节拍, 必须在 1ms 定时中断里周期调用
     * @note  它跑在中断上下文, 内部不再关中断; 也正因为如此, 不要在中断以外
     *        的地方调它, 否则和 AddEvent() 那侧会打架
     */
    void Timer1msCalculateCallback();

protected:
    //
    // 事件缓冲区深度, 一个事件 2 bytes, 30 个一共 60 bytes
    static constexpr uint16_t kMaxMusicNoteEvent = 30;

    // 时值非法(None)时退化成的最短音长(ms), 保证每个音符至少占满一个节拍
    static constexpr uint32_t kMinNoteMs = 1;

    drv::BuzzerPassive *buzzer_;
    alg::StaticQueue<MusicNoteEvent, kMaxMusicNoteEvent> event_queue_;

    // 当前状态
    Status status_ = Status::kIdle;
    // 暂停前处在哪个状态, Resume() 要回到这里
    Status resume_status_ = Status::kIdle;
    // 当前这个音符/休止符还剩多少 ms, 暂停时冻结
    uint32_t remain_ms_ = 0;

    // 速度(BPM)
    float bpm_ = static_cast<float>(kDefaultBpm);
    // 音符之间的静音间隔(ms)
    uint16_t articulation_gap_ms_ = kDefaultArticulationGapMs;

    // 时值 -> 毫秒, 按当前速度换算
    uint32_t NoteValueToMs(MusicNoteValue value) const;
    // 把一个事件装进去立刻生效: 设频率和状态, 该响的响该静音的静音
    void LoadEvent(const MusicNoteEvent &event);
    // 从队列里取一个事件再装进去
    void LoadNextEvent();
    // 当前这个音符/休止符放完了, 决定下一步是接着放、隔一下再放、还是收工
    void OnEventFinished();

    // 状态机, 1ms 调用
    void FiniteStateMachine();
};

//
} // namespace dev


#endif
