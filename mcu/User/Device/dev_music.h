/**
* @file dev_music.h
* @author lyh
* @date 2026-10-17
* @brief 乐理基础定义: 音高、时值、音符事件, 以及它们到物理量的换算
*
* 这一层只回答"音乐是什么", 不关心"怎么发声":
*      MusicNote        音高, 半音阶 C1 ~ B7 连续排列(休止符 Stop 排在第 0 个)
*      MusicNoteValue   时值, 按位旗标, 可以按位或组合出附点音符
*      MusicNoteEvent   音高 + 时值, 一个包 2 bytes
*
* 三个换算函数在 dev_music.cpp 里实现, 常量只占 48 bytes, 也不依赖 libm:
*      MusicNoteToFrequency()    音高 -> 频率(Hz), 十二平均律, A4 = 440Hz
*      MusicNoteValueToBeats()   时值 -> 拍数, 四分音符 = 1 拍
*      IsRest()                  这个事件是不是休止符
*/
#ifndef DEV_MUSIC_H
#define DEV_MUSIC_H

#include <cstdint>

namespace dev
{
//

// 音高, 半音阶连续排列, 枚举值就是半音序号, 可以直接拿去换算频率
//      音域 C1 ~ B7, 共 84 个半音, 对应 32.7Hz ~ 3951Hz
//      升号写成 s, 降号写成 b, 同音异名的两套写法是同一个值(Db1 == Cs1)
//      所以别把 Cs1 和 Db1 同时写进一个 switch 的 case, 那会当成重复分支
enum class MusicNote : uint8_t
{
    kStop = 0,   // 休止符, 不出声, 排在 0 是为了让"有音高的音"从 1 开始连续

    kC1,       kCs1,   kDb1 = kCs1,
    kD1,       kDs1,   kEb1 = kDs1,
    kE1,
    kF1,       kFs1,   kGb1 = kFs1,
    kG1,       kGs1,   kAb1 = kGs1,
    kA1,       kAs1,   kBb1 = kAs1,
    kB1,

    kC2,       kCs2,   kDb2 = kCs2,
    kD2,       kDs2,   kEb2 = kDs2,
    kE2,
    kF2,       kFs2,   kGb2 = kFs2,
    kG2,       kGs2,   kAb2 = kGs2,
    kA2,       kAs2,   kBb2 = kAs2,
    kB2,

    kC3,       kCs3,   kDb3 = kCs3,
    kD3,       kDs3,   kEb3 = kDs3,
    kE3,
    kF3,       kFs3,   kGb3 = kFs3,
    kG3,       kGs3,   kAb3 = kGs3,
    kA3,       kAs3,   kBb3 = kAs3,
    kB3,

    kC4,       kCs4,   kDb4 = kCs4,
    kD4,       kDs4,   kEb4 = kDs4,
    kE4,
    kF4,       kFs4,   kGb4 = kFs4,
    kG4,       kGs4,   kAb4 = kGs4,
    kA4,       kAs4,   kBb4 = kAs4,
    kB4,

    kC5,       kCs5,   kDb5 = kCs5,
    kD5,       kDs5,   kEb5 = kDs5,
    kE5,
    kF5,       kFs5,   kGb5 = kFs5,
    kG5,       kGs5,   kAb5 = kGs5,
    kA5,       kAs5,   kBb5 = kAs5,
    kB5,

    kC6,       kCs6,   kDb6 = kCs6,
    kD6,       kDs6,   kEb6 = kDs6,
    kE6,
    kF6,       kFs6,   kGb6 = kFs6,
    kG6,       kGs6,   kAb6 = kGs6,
    kA6,       kAs6,   kBb6 = kAs6,
    kB6,

    kC7,       kCs7,   kDb7 = kCs7,
    kD7,       kDs7,   kEb7 = kDs7,
    kE7,
    kF7,       kFs7,   kGb7 = kFs7,
    kG7,       kGs7,   kAb7 = kGs7,
    kA7,       kAs7,   kBb7 = kAs7,
    kB7,
};

// 频率换算是拿枚举值当半音序号用的, 前提写错了这里直接编译不过:
// 尤其是降号别名忘了写 "= CsN" 的时候, 会自己占一个号把后面全部顶歪
static_assert(static_cast<uint8_t>(MusicNote::kC1) == 1, "音高必须从 Stop 之后连续编号");
static_assert(static_cast<uint8_t>(MusicNote::kC4) == 37, "音高必须连续编号, 降号别名不能占号");

// 音符时值, 可按位或进行组合
//
// 每个旗标都是独立的 1 bit, 数值正好是"几分之一拍"的倒数关系,
// 所以组合起来直接相加就得到复合时值, 白送一个附点音符:
//      Quarter | Eighth  = 1 + 0.5 = 1.5 拍, 即附点四分音符
enum class MusicNoteValue : uint8_t
{
    kNone      = 0,          // 空时值, 视为非法, 播放时会退化成最短音
    kWhole     = 1 << 1,     // 全音符
    kHalf      = 1 << 2,     // 二分音符
    kQuarter   = 1 << 3,     // 四分音符
    kEighth    = 1 << 4,     // 八分音符
    kSixteenth = 1 << 5,     // 十六分音符
};

// 时值按位或, 用来拼出附点音符之类的复合时值
constexpr MusicNoteValue operator|(MusicNoteValue lhs, MusicNoteValue rhs)
{
    return static_cast<MusicNoteValue>(static_cast<uint8_t>(lhs) | static_cast<uint8_t>(rhs));
}

constexpr MusicNoteValue operator&(MusicNoteValue lhs, MusicNoteValue rhs)
{
    return static_cast<MusicNoteValue>(static_cast<uint8_t>(lhs) & static_cast<uint8_t>(rhs));
}

// 音符+节拍, 一个包 2 bytes
struct MusicNoteEvent
{
    MusicNote      pitch;   // 音高
    MusicNoteValue value;   // 时值
};

// 是不是休止符(不出声, 只走时间)
bool IsRest(const MusicNoteEvent &event);

/**
 * @brief 时值 -> 拍数(四分音符 = 1 拍)
 * @param value 时值, 可以是按位或组合出来的复合时值
 * @return 拍数, 非法时值(None)返回 0
 *
 * 每个旗标对应的拍数就是 32 / 旗标值, 所以几个旗标同时置位时相加即可:
 *      Whole 4 拍 / Half 2 拍 / Quarter 1 拍 / Eighth 0.5 拍 / Sixteenth 0.25 拍
 */
float MusicNoteValueToBeats(MusicNoteValue value);

/**
 * @brief 音高 -> 频率(Hz), 十二平均律, A4 = 440Hz
 * @param note 音高
 * @return 频率(Hz), 休止符返回 0
 *
 * 不存 84 项的大表, 只存相对 A4 的 12 个半音比率, 八度部分用整数倍频完成,
 * 因此常量只有 48 bytes; 也不用 pow(), 不引入 libm。
 */
float MusicNoteToFrequency(MusicNote note);

//
} // namespace dev

namespace music
{
// 

// 音符测试
inline constexpr dev::MusicNoteEvent g_music_event_test[] = {
    {dev::MusicNote::kC5, dev::MusicNoteValue::kQuarter},
    {dev::MusicNote::kD5, dev::MusicNoteValue::kQuarter},
    {dev::MusicNote::kE5, dev::MusicNoteValue::kQuarter},
    {dev::MusicNote::kF5, dev::MusicNoteValue::kQuarter},
    {dev::MusicNote::kG5, dev::MusicNoteValue::kQuarter},
    {dev::MusicNote::kA5, dev::MusicNoteValue::kQuarter},
    {dev::MusicNote::kB5, dev::MusicNoteValue::kQuarter},
    {dev::MusicNote::kC6, dev::MusicNoteValue::kQuarter},
};
inline constexpr uint8_t kMusicEventTestLength =
    static_cast<uint8_t>(sizeof(g_music_event_test) / sizeof(g_music_event_test[0]));


// 大东北是我的家乡片段
inline constexpr dev::MusicNoteEvent g_music_dadongbei[] = {
    {dev::MusicNote::kD6, dev::MusicNoteValue::kQuarter},
    {dev::MusicNote::kD6, dev::MusicNoteValue::kEighth | dev::MusicNoteValue::kSixteenth},
    {dev::MusicNote::kC6, dev::MusicNoteValue::kSixteenth},
    {dev::MusicNote::kD6, dev::MusicNoteValue::kEighth},
    {dev::MusicNote::kA5, dev::MusicNoteValue::kEighth},
    {dev::MusicNote::kC6, dev::MusicNoteValue::kQuarter},
    {dev::MusicNote::kA5, dev::MusicNoteValue::kEighth | dev::MusicNoteValue::kSixteenth},
    {dev::MusicNote::kC6, dev::MusicNoteValue::kSixteenth},
    {dev::MusicNote::kA5, dev::MusicNoteValue::kEighth},
    {dev::MusicNote::kE6, dev::MusicNoteValue::kEighth},
    {dev::MusicNote::kD6, dev::MusicNoteValue::kQuarter},
    {dev::MusicNote::kStop, dev::MusicNoteValue::kQuarter},

    {dev::MusicNote::kD6, dev::MusicNoteValue::kQuarter},
    {dev::MusicNote::kF6, dev::MusicNoteValue::kEighth | dev::MusicNoteValue::kSixteenth},
    {dev::MusicNote::kD6, dev::MusicNoteValue::kSixteenth},
    {dev::MusicNote::kG6, dev::MusicNoteValue::kEighth},
    {dev::MusicNote::kF6, dev::MusicNoteValue::kEighth},
    {dev::MusicNote::kF6, dev::MusicNoteValue::kEighth},
    {dev::MusicNote::kD6, dev::MusicNoteValue::kEighth},
    {dev::MusicNote::kD6, dev::MusicNoteValue::kEighth},
    {dev::MusicNote::kC6, dev::MusicNoteValue::kEighth},
    {dev::MusicNote::kG5, dev::MusicNoteValue::kEighth},
    {dev::MusicNote::kC6, dev::MusicNoteValue::kEighth},
    {dev::MusicNote::kA5, dev::MusicNoteValue::kQuarter},
    {dev::MusicNote::kStop, dev::MusicNoteValue::kQuarter},
};
inline constexpr uint8_t kMusicDadongbei =
    static_cast<uint8_t>(sizeof(g_music_dadongbei) / sizeof(g_music_dadongbei[0]));


// 通过提示音: 上行三音 + 收尾长音, 一听就知道是好结果
inline constexpr dev::MusicNoteEvent g_music_success[] = {
    {dev::MusicNote::kC6, dev::MusicNoteValue::kEighth},
    {dev::MusicNote::kE6, dev::MusicNoteValue::kEighth},
    {dev::MusicNote::kG6, dev::MusicNoteValue::kEighth},
    {dev::MusicNote::kC7, dev::MusicNoteValue::kQuarter},
};
inline constexpr uint8_t kMusicSuccess =
    static_cast<uint8_t>(sizeof(g_music_success) / sizeof(g_music_success[0]));


// 失败提示音: 下行低音, 和通过提示音形成明显对比
inline constexpr dev::MusicNoteEvent g_music_fail[] = {
    {dev::MusicNote::kG4, dev::MusicNoteValue::kEighth},
    {dev::MusicNote::kE4, dev::MusicNoteValue::kEighth},
    {dev::MusicNote::kC4, dev::MusicNoteValue::kQuarter},
};
inline constexpr uint8_t kMusicFail =
    static_cast<uint8_t>(sizeof(g_music_fail) / sizeof(g_music_fail[0]));


} // namespace music


#endif
