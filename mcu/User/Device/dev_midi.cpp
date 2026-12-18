/**
* @file dev_midi.cpp
* @author lyh
* @date 2026-10-17
* @brief 基于无源蜂鸣器的简易 MIDI 播放器实现
*
* 播放的推进全在 FiniteStateMachine() 里, 1ms 走一步:
*      Idle      队列里一有事件就装一个进去, 开播
*      PlayNote  倒计时时值, 走完换下一个
*      Rest      倒计时静音(休止符或音符间隔), 走完换下一个
*      Paused    倒计时冻住, 什么都不做
*
* 换音符时要不要再插一小段静音, 由 OnEventFinished() 一处决定。
*/
#include "dev_midi.h"
#include "alg_math.h"

namespace dev
{
//
// ---------------------------- 对外接口 ----------------------------

void Midi::Init(uint16_t beat)
{
    // 蜂鸣器本身的 Init() 由 BSP 负责, 这里只把播放状态归零
    Stop();
    SetBeat(static_cast<float>(beat));
}

void Midi::SetBeat(float beat)
{
    alg::MathClamp(beat, kMinBpm, kMaxBpm);

    drv::IrqGuard guard;
    bpm_ = beat;
}

void Midi::SetArticulationGapMs(uint16_t gap_ms)
{
    drv::IrqGuard guard;
    articulation_gap_ms_ = gap_ms;
}

void Midi::PlayEventNow(const MusicNoteEvent &event)
{
    drv::IrqGuard guard;

    // "立刻播放"的语义是打断当前: 队列整个丢掉, 暂停状态也一并解除
    event_queue_.clear();
    resume_status_ = Status::kIdle;

    LoadEvent(event);
}

bool Midi::AddEvent(const MusicNoteEvent &event)
{
    drv::IrqGuard guard;

    return event_queue_.push(event);
}

uint8_t Midi::AddEvents(const MusicNoteEvent *event, uint8_t len)
{
    if ((event == nullptr) || (len == 0))
    {
        return 0;
    }

    // 整批一起关中断: 免得状态机在批量塞到一半的时候就开始播
    drv::IrqGuard guard;

    uint8_t added = 0;

    for (uint8_t i = 0; i < len; ++i)
    {
        if (!event_queue_.push(event[i]))
        {
            break;      // 队满, 后面的都塞不进去了
        }

        ++added;
    }

    return added;
}

void Midi::Stop()
{
    drv::IrqGuard guard;

    event_queue_.clear();
    status_ = Status::kIdle;
    resume_status_ = Status::kIdle;
    remain_ms_ = 0;

    buzzer_->Off();
}

void Midi::Pause()
{
    // 没在放, 或者本来就暂停着, 都直接忽略
    if ((status_ != Status::kPlayNote) && (status_ != Status::kRest))
    {
        return;
    }

    drv::IrqGuard guard;

    resume_status_ = status_;
    status_ = Status::kPaused;

    // 暂停期间静音, remain_ms_ 冻结在原地
    buzzer_->Off();
}

void Midi::Resume()
{
    if (status_ != Status::kPaused)
    {
        return;
    }

    drv::IrqGuard guard;

    status_ = resume_status_;

    // 暂停前在出声的把声音接回去, 在走休止符的继续静音
    if (status_ == Status::kPlayNote)
    {
        buzzer_->On();
    }
}

void Midi::ClearQueue()
{
    drv::IrqGuard guard;

    // 只丢缓冲区: 正在响的那个音符会照常放完, 然后回到空闲
    event_queue_.clear();
}

// ---------------------------- 状态机 ----------------------------

void Midi::Timer1msCalculateCallback()
{
    FiniteStateMachine();
}

/**
 * @brief 1ms 一步的状态机
 *
 * 只有 PlayNote / Rest 两个状态需要数时间, 而且数法完全一样,
 * 所以合并成一个 case 走。
 */
void Midi::FiniteStateMachine()
{
    switch (status_)
    {
    case Status::kIdle:
        if (!event_queue_.empty())
        {
            LoadNextEvent();
        }
        else if (buzzer_->IsOn())
        {
            // 兜底: 没东西要播的时候别一直响
            buzzer_->Off();
        }
        break;

    case Status::kPlayNote:
    case Status::kRest:
        if (remain_ms_ > 0)
        {
            --remain_ms_;
        }

        if (remain_ms_ == 0)
        {
            OnEventFinished();
        }
        break;

    case Status::kPaused:
        // 倒计时冻住, 一步都不走
        break;
    }
}

/**
 * @brief 当前这个音符/休止符放完了, 决定下一步干什么
 *
 * 刚放完的是音符、且队列里下一个还是音符, 就插一段固定间隔再放,
 * 否则直接取下一个。间隔和休止符走的是同一个 Rest 状态、同一套倒计时,
 * 区别只在于"插不插"这个判断发生在进 Rest 之前, 所以不会来回插。
 */
void Midi::OnEventFinished()
{
    // 这一段有效期结束了, 不管接下来是什么, 先静音
    buzzer_->Off();

    MusicNoteEvent next;

    if (!event_queue_.peek(&next))
    {
        // 缓冲区放空, 收工
        status_ = Status::kIdle;
        remain_ms_ = 0;
        return;
    }

    if ((status_ == Status::kPlayNote) && (articulation_gap_ms_ > 0) && !IsRest(next))
    {
        status_ = Status::kRest;
        remain_ms_ = articulation_gap_ms_;
        return;
    }

    LoadNextEvent();
}

/**
 * @brief 从队列里取一个事件再装进去
 */
void Midi::LoadNextEvent()
{
    MusicNoteEvent event;

    if (!event_queue_.pop(&event))
    {
        // 调用前都查过队列非空, 这里只是兜底
        buzzer_->Off();
        status_ = Status::kIdle;
        remain_ms_ = 0;
        return;
    }

    LoadEvent(event);
}

/**
 * @brief 把一个事件装进去立刻生效
 * @param event 音高 + 时值
 *
 * 休止符和音符的区别只有一件事: 要不要给蜂鸣器通电。
 * 时值都在这里就换算成毫秒了, 之后状态机只管倒计时。
 */
void Midi::LoadEvent(const MusicNoteEvent &event)
{
    remain_ms_ = NoteValueToMs(event.value);

    if (IsRest(event))
    {
        // 休止符: 不出声, 只走时间
        buzzer_->Off();
        status_ = Status::kRest;
        return;
    }

    buzzer_->SetFrequency(MusicNoteToFrequency(event.pitch));
    buzzer_->On();
    status_ = Status::kPlayNote;
}

/**
 * @brief 时值 -> 毫秒
 * @param value 时值, 允许是组合出来的附点时值
 * @return 时长(ms), 非法时值退化成 kMinNoteMs
 */
uint32_t Midi::NoteValueToMs(MusicNoteValue value) const
{
    const float beats = MusicNoteValueToBeats(value);

    // bpm_ 在 SetBeat() 里限过幅, 不会出现除零或者量级离谱的毫秒数
    const float ms_per_beat = 60000.0f / bpm_;

    uint32_t ms = static_cast<uint32_t>((beats * ms_per_beat) + 0.5f);

    if (ms < kMinNoteMs)
    {
        // 时值为空(None)的时候会算成 0, 那样状态机会原地打转, 兜个底
        ms = kMinNoteMs;
    }

    return ms;
}

//
} // namespace dev
