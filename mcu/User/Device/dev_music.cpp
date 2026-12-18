/**
* @file dev_music.cpp
* @author lyh
* @date 2026-10-17
* @brief 
*
*/
#include "dev_music.h"

namespace dev
{
//

bool IsRest(const MusicNoteEvent &event)
{
    return event.pitch == MusicNote::kStop;
}

float MusicNoteValueToBeats(MusicNoteValue value)
{
    const uint8_t flags = static_cast<uint8_t>(value);
    float beats = 0.0f;

    if (flags & static_cast<uint8_t>(MusicNoteValue::kWhole))     beats += 4.0f;
    if (flags & static_cast<uint8_t>(MusicNoteValue::kHalf))      beats += 2.0f;
    if (flags & static_cast<uint8_t>(MusicNoteValue::kQuarter))   beats += 1.0f;
    if (flags & static_cast<uint8_t>(MusicNoteValue::kEighth))    beats += 0.5f;
    if (flags & static_cast<uint8_t>(MusicNoteValue::kSixteenth)) beats += 0.25f;

    return beats;
}

float MusicNoteToFrequency(MusicNote note)
{
    // 相对 A4 的 12 个半音频率比 2^(n/12), 从 A 起数: A A# B C C# D D# E F F# G G#
    static const float kSemitoneRatio[12] =
    {
        1.00000000f, 1.05946309f, 1.12246205f, 1.18920712f,
        1.25992105f, 1.33483985f, 1.41421356f, 1.49830708f,
        1.58740105f, 1.68179283f, 1.78179744f, 1.88774863f,
    };

    constexpr int   kMidiNoteC1 = 24;       // MIDI 音符号里 C1 是 24(C4 是 60)
    constexpr int   kMidiNoteA4 = 69;       // MIDI 音符号里 A4 是 69, 就是 440Hz
    constexpr float kA4FreqHz   = 440.0f;

    const int index = static_cast<int>(note) - 1;   // 减掉排在第 0 个的 Stop

    if (index < 0)
    {
        return 0.0f;    // 休止符没有音高
    }

    const int midi_note = kMidiNoteC1 + index;
    const int offset    = midi_note - kMidiNoteA4;

    // 拆成"整数个八度 + 12 以内的半音"
    // C++ 的 % 对负数结果是负的, 要自己掰回 [0, 11]
    int octave   = offset / 12;
    int semitone = offset % 12;

    if (semitone < 0)
    {
        semitone += 12;
        --octave;
    }

    float freq = kA4FreqHz * kSemitoneRatio[semitone];

    // 八度用乘除 2 完成, 2 的整数次幂在浮点里是精确的
    while (octave > 0)
    {
        freq *= 2.0f;
        --octave;
    }

    while (octave < 0)
    {
        freq *= 0.5f;
        ++octave;
    }

    return freq;
}

//
} // namespace dev
