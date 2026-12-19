/**
 * @file    mod_indicators.cpp
 * @author  lyh
 * @date    2026-12-20
 * @brief   指示灯与提示音管理系统实现
 */
#include "mod_indicators.h"

#include "dev_music.h"

namespace mod
{

namespace
{

constexpr uint32_t kSlowBlinkPeriodMs = 1000;   // 校准慢闪周期
constexpr uint32_t kFastBlinkPeriodMs = 200;    // 故障/低电量快闪周期
constexpr uint32_t kStallSoundIntervalMs = 800; // 堵转提示音重复间隔
constexpr uint8_t kLowBatteryLevel = 10;        // 低电量阈值, %

// 链路提示音
constexpr dev::MusicNoteEvent kSoundLinkOn[] = {
    {dev::MusicNote::kG5, dev::MusicNoteValue::kEighth},
    {dev::MusicNote::kD6, dev::MusicNoteValue::kEighth},
};
constexpr dev::MusicNoteEvent kSoundLinkOff[] = {
    {dev::MusicNote::kD6, dev::MusicNoteValue::kEighth},
    {dev::MusicNote::kG5, dev::MusicNoteValue::kEighth},
};

// 低电量提示音
constexpr dev::MusicNoteEvent kSoundLowBattery[] = {
    {dev::MusicNote::kC4, dev::MusicNoteValue::kEighth},
    {dev::MusicNote::kC4, dev::MusicNoteValue::kEighth},
};

// 故障告警音
constexpr dev::MusicNoteEvent kSoundFault[] = {
    {dev::MusicNote::kG4, dev::MusicNoteValue::kEighth},
    {dev::MusicNote::kE4, dev::MusicNoteValue::kEighth},
    {dev::MusicNote::kG4, dev::MusicNoteValue::kEighth},
};

// 电机堵转/异常提示音: 两声高音
constexpr dev::MusicNoteEvent kSoundMotorStall[] = {
    {dev::MusicNote::kG6, dev::MusicNoteValue::kEighth},
    {dev::MusicNote::kG6, dev::MusicNoteValue::kEighth},
};

// 开机成功提示音
constexpr dev::MusicNoteEvent kSoundStartupSuccess[] = {
    {dev::MusicNote::kC6, dev::MusicNoteValue::kEighth},
    {dev::MusicNote::kE6, dev::MusicNoteValue::kEighth},
    {dev::MusicNote::kG6, dev::MusicNoteValue::kEighth},
    {dev::MusicNote::kC7, dev::MusicNoteValue::kQuarter},
    // {dev::MusicNote::kC6, dev::MusicNoteValue::kQuarter},
    // {dev::MusicNote::kD6, dev::MusicNoteValue::kQuarter},
    // {dev::MusicNote::kG6, dev::MusicNoteValue::kQuarter},
    // {dev::MusicNote::kStop, dev::MusicNoteValue::kQuarter},
};

// 开机失败提示音: 下行低音
constexpr dev::MusicNoteEvent kSoundStartupFail[] = {
    {dev::MusicNote::kG4, dev::MusicNoteValue::kEighth},
    {dev::MusicNote::kE4, dev::MusicNoteValue::kEighth},
    {dev::MusicNote::kC4, dev::MusicNoteValue::kQuarter},
};

/**
 * @brief 编译期获取数组元素个数, 并转为 Midi::AddEvents() 需要的 uint8_t
 * @tparam T 数组元素类型
 * @tparam N 数组长度, 由数组引用参数自动推导
 * @return 数组元素个数
 * @note 传入数组本身即可, 不需要再手写 sizeof(arr) / sizeof(arr[0])
 */
template <typename T, size_t N>
constexpr uint8_t ArrayCount(const T (&)[N])
{
    return static_cast<uint8_t>(N);
}

} // namespace

Indicators::Indicators(drv::Led &comm_led, drv::Led &link_led,
                       drv::Led &pwr1_led, drv::Led &pwr2_led, drv::Led &pwr3_led,
                       dev::Midi &midi)
    : comm_led_(comm_led),
      link_led_(link_led),
      pwr1_led_(pwr1_led),
      pwr2_led_(pwr2_led),
      pwr3_led_(pwr3_led),
      midi_(midi)
{
}

void Indicators::Init()
{
    ms_ = 0;
    system_state_ = SystemState::kReady;
    link_online_ = false;
    battery_known_ = false;
    battery_level_ = 0;
    low_battery_active_ = false;
    motor_stalled_ = false;
    stall_sound_last_ms_ = 0;
    sound_preempt_ = false;
    sound_priority_ = kPriorityNone;
    sound_started_ = false;

    comm_led_.Off();
    link_led_.Off();
    pwr1_led_.Off();
    pwr2_led_.Off();
    pwr3_led_.Off();
}

void Indicators::PlaySound(SoundPriority priority,
                           const dev::MusicNoteEvent *events, uint8_t count)
{
    if (events == nullptr || count == 0u)
    {
        return;
    }

    if (!sound_preempt_)
    {
        // 默认模式: 追加到 MIDI 队列, 不打断当前音效
        midi_.AddEvents(events, count);
        return;
    }

    // 抢占模式: 同级或更低优先级不打断当前正在播放的音效
    if (sound_priority_ >= priority &&
        (sound_started_ || midi_.IsPlaying()))
    {
        return;
    }

    midi_.Stop();
    midi_.AddEvents(events, count);
    sound_priority_ = static_cast<uint8_t>(priority);
    sound_started_ = false;
}

void Indicators::SetSoundPreempt(bool enabled)
{
    sound_preempt_ = enabled;
    sound_priority_ = kPriorityNone;
    sound_started_ = false;
}

void Indicators::SetSystemState(SystemState state)
{
    if (state == SystemState::kFault && system_state_ != SystemState::kFault)
    {
        PlaySound(kPriorityFault, kSoundFault, ArrayCount(kSoundFault));
    }
    system_state_ = state;
}

void Indicators::SetLinkOnline(bool online)
{
    if (online == link_online_)
    {
        return;
    }

    link_online_ = online;
    if (online)
    {
        PlaySound(kPriorityLink, kSoundLinkOn, ArrayCount(kSoundLinkOn));
    }
    else
    {
        PlaySound(kPriorityLink, kSoundLinkOff, ArrayCount(kSoundLinkOff));
    }
}

void Indicators::SetBatteryLevel(uint8_t level)
{
    if (level > 100u)
    {
        level = 100u;
    }

    const bool low = (level < kLowBatteryLevel);
    if (low && !low_battery_active_)
    {
        low_battery_active_ = true;
        PlaySound(kPriorityLowBattery, kSoundLowBattery,
                  ArrayCount(kSoundLowBattery));
    }
    else if (!low)
    {
        low_battery_active_ = false;
    }

    battery_level_ = level;
    battery_known_ = true;
}

void Indicators::SetMotorStalled(bool stalled)
{
    if (stalled)
    {
        if (!motor_stalled_ ||
            static_cast<uint32_t>(ms_ - stall_sound_last_ms_) >= kStallSoundIntervalMs)
        {
            motor_stalled_ = true;
            stall_sound_last_ms_ = ms_;
            PlaySound(kPriorityMotorStall, kSoundMotorStall,
                      ArrayCount(kSoundMotorStall));
        }
    }
    else
    {
        motor_stalled_ = false;
    }
}

void Indicators::PlayStartup(bool success)
{
    if (success)
    {
        PlaySound(kPriorityStartup, kSoundStartupSuccess,
                  ArrayCount(kSoundStartupSuccess));
    }
    else
    {
        PlaySound(kPriorityStartup, kSoundStartupFail,
                  ArrayCount(kSoundStartupFail));
    }
}

void Indicators::Timer1msCallback()
{
    ms_++;

    // 提示音优先级在播放结束后复位, 允许后续事件再次触发
    const bool playing = midi_.IsPlaying();
    if (playing)
    {
        sound_started_ = true;
    }
    else if (sound_started_)
    {
        sound_started_ = false;
        sound_priority_ = kPriorityNone;
    }

    // LED_BLE: 链路在线常亮
    if (link_online_)
    {
        link_led_.On();
    }
    else
    {
        link_led_.Off();
    }

    // LED_COMM: 系统状态
    if (system_state_ == SystemState::kReady)
    {
        comm_led_.On();
    }
    else if (system_state_ == SystemState::kCalibrating)
    {
        if ((ms_ % kSlowBlinkPeriodMs) < (kSlowBlinkPeriodMs / 2u))
        {
            comm_led_.On();
        }
        else
        {
            comm_led_.Off();
        }
    }
    else
    {
        if ((ms_ % kFastBlinkPeriodMs) < (kFastBlinkPeriodMs / 2u))
        {
            comm_led_.On();
        }
        else
        {
            comm_led_.Off();
        }
    }

    // LED_PWR_1/2/3: 电量三格, 低于 10% 三格快闪
    if (!battery_known_)
    {
        pwr1_led_.Off();
        pwr2_led_.Off();
        pwr3_led_.Off();
    }
    else if (battery_level_ < kLowBatteryLevel)
    {
        const bool on = (ms_ % kFastBlinkPeriodMs) < (kFastBlinkPeriodMs / 2u);
        if (on)
        {
            pwr1_led_.On();
            pwr2_led_.On();
            pwr3_led_.On();
        }
        else
        {
            pwr1_led_.Off();
            pwr2_led_.Off();
            pwr3_led_.Off();
        }
    }
    else if (battery_level_ >= 75u)
    {
        pwr1_led_.On();
        pwr2_led_.On();
        pwr3_led_.On();
    }
    else if (battery_level_ >= 50u)
    {
        pwr1_led_.On();
        pwr2_led_.On();
        pwr3_led_.Off();
    }
    else
    {
        pwr1_led_.On();
        pwr2_led_.Off();
        pwr3_led_.Off();
    }
}

} // namespace mod
