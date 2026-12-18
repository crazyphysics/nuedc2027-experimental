#ifndef DEV_QEI_H
#define DEV_QEI_H

#include <cstdint>

namespace dev
{


// 非法跳变（AB 同时变化）不计数，仅累加错误计数。
// A、B 两路 ISR 优先级必须相同，ISR 中读完电平后调用 Update()。
class QuadratureDecoder
{
public:
    // 选择哪一相领先时计为正转
    enum class PositiveDirection : uint8_t
    {
        kALeading,  // A 领先 B（B 滞后 A）为正：00 -> 10 -> 11 -> 01 -> 00
        kBLeading   // B 领先 A（A 滞后 B）为正：00 -> 01 -> 11 -> 10 -> 00
    };

    // 使能中断之前调用，只记录初始状态，计数清零
    void Init(bool a, bool b, PositiveDirection positive_direction)
    {
        prev_state_ = MakeState(a, b);
        direction_sign_ = (positive_direction == PositiveDirection::kALeading) ? 1 : -1;
        count_ = 0;
        error_count_ = 0;
        last_count_ = 0;
        now_speed_ = 0.0f;
    }

    // ISR 中调用，a、b 为当前电平
    void Update(bool a, bool b)
    {
        const uint8_t curr_state = MakeState(a, b);
        const int8_t delta = static_cast<int8_t>(
            kDeltaTable[(prev_state_ << 2) | curr_state] * direction_sign_);
        const uint32_t is_illegal = ((prev_state_ ^ curr_state) == 3u) ? 1u : 0u;

        // int8 转 uint32 为模 2^32 转换，-1 变为 0xFFFFFFFF，相加即回绕减 1
        count_ = count_ + static_cast<uint32_t>(delta);
        error_count_ = error_count_ + is_illegal;
        prev_state_ = curr_state;
    }

    // 有符号解释的计数值
    int32_t GetCount() const
    {
        return static_cast<int32_t>(count_);
    }

    // 非法跳变次数（uint32 回绕），仅用于诊断
    uint32_t GetErrorCount() const
    {
        return error_count_;
    }

    // 设置每转计数: 编码器线数 * 4 * 减速比, 由应用按实际参数配置
    void SetCountsPerRev(float counts_per_rev)
    {
        counts_per_rev_ = counts_per_rev;
    }

    // 定时回调, 计算当前角速度并保存到 now_speed_
    // dt_s: 距上次调用的时间, 单位秒
    void TimerUpdateCallback(float dt_s)
    {
        const uint32_t count = count_;
        const uint32_t delta = count - last_count_;
        last_count_ = count;

        if (counts_per_rev_ <= 0.0f || dt_s <= 0.0f)
        {
            now_speed_ = 0.0f;
            return;
        }

        // delta 按无符号回绕, 转回有符号后得到正负转速
        now_speed_ = static_cast<float>(static_cast<int32_t>(delta)) *
                     kTwoPi / counts_per_rev_ / dt_s;
    }

    // 最近一次 TimerUpdateCallback() 计算出的角速度, 单位 rad/s
    float GetSpeedRad() const
    {
        return now_speed_;
    }

private:
    static uint8_t MakeState(bool a, bool b)
    {
        return static_cast<uint8_t>((a ? 2u : 0u) | (b ? 1u : 0u));
    }

    // 索引 = (上一次状态 << 2) | 当前状态，状态 = (A << 1) | B，按 A 领先为正
    static constexpr int8_t kDeltaTable[16] =
    {
    //  cur: 00  01  10  11
              0, -1, +1,  0,   // prev 00
             +1,  0,  0, -1,   // prev 01
             -1,  0,  0, +1,   // prev 10
              0, +1, -1,  0    // prev 11
    };

    static constexpr float kTwoPi = 6.283185307179586f;

    volatile uint32_t count_ = 0;        // ISR 写，其他上下文读
    volatile uint32_t error_count_ = 0;  // ISR 写，其他上下文读
    uint32_t last_count_ = 0;            // TimerUpdateCallback() 访问
    float counts_per_rev_ = 0.0f;        // 四倍频和减速比之后的每转计数
    float now_speed_ = 0.0f;             // 最近一次回调算出的角速度, rad/s
    uint8_t prev_state_ = 0;             // 仅 ISR 访问
    int8_t direction_sign_ = 1;          // Init 后只读，+1 或 -1
};

} // namespace dev

#endif  // DEV_QEI_H
