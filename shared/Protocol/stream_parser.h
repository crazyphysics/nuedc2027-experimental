/**
* @file stream_parser.h
* @author lyh
* @date 2026-11-02
* @brief 字节流分帧与解包
*
* 输入是任意切分的字节流(可能一帧拆多次、多帧粘一起、夹杂噪声),
* 输出是逐帧的 type / payload / length。
*
* 分帧靠 length 字段而非转义, 因此 payload 中允许出现 0xA5 / 0x5A。
* 任一帧校验失败后, 解析器从已缓存字节中向后搜索下一个 0xA5 并原地重放,
* 保证坏帧"吞掉"的好帧仍能被恢复。
*/
#ifndef STREAM_PARSER_H
#define STREAM_PARSER_H

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "frame.h"

namespace proto
{

/**
 * @brief 流解析器
 */
class StreamParser
{
public:
    /**
     * @brief 逐字节喂入
     *
     * @param byte 输入字节
     * @return true 表示收到一个完整且校验通过的帧, 随后可调用
     *         type() / payload() / length(); 本次数据在下一次 Feed 前有效
     */
    bool Feed(uint8_t byte)
    {
        if (state_ == State::kWaitHead)
        {
            if (byte != kFrameHead)
            {
                return false;
            }
            frame_buffer_[0] = byte;
            frame_length_ = 1;
            state_ = State::kInFrame;
            return false;
        }

        // 刚收到帧头又遇到 0xA5: 视为连续帧头, 以最新一个为准
        if (frame_length_ == 1 && byte == kFrameHead)
        {
            return false;
        }

        if (frame_length_ >= kMaxWireSize)
        {
            Reset();
            return false;
        }
        frame_buffer_[frame_length_++] = byte;

        for (;;)
        {
            // 至少已有 type 与 length 两字节
            if (frame_length_ < 3)
            {
                return false;
            }

            // 线上帧总长 = 帧头 + type + length + payload + crc16 + 帧尾
            const size_t expected =
                static_cast<size_t>(frame_buffer_[2]) + 2 + kFrameOverhead;

            if (frame_length_ < expected)
            {
                return false;
            }

            bool valid = frame_buffer_[expected - 1] == kFrameTail;
            uint8_t type = 0;
            const uint8_t* payload = nullptr;
            uint8_t length = 0;
            if (valid)
            {
                valid = UnpackFrame(frame_buffer_ + 1, expected - 2,
                                    &type, &payload, &length);
            }

            if (valid)
            {
                if (length != 0)
                {
                    std::memcpy(payload_buffer_, payload, length);
                }
                type_ = type;
                length_ = length;
                payload_ = payload_buffer_;

                // 重同步时可能已把后续帧的字节一并缓存, 保留这段盈余
                const size_t surplus = frame_length_ - expected;
                if (surplus != 0)
                {
                    std::memmove(frame_buffer_, frame_buffer_ + expected,
                                 surplus);
                    frame_length_ = surplus;
                    state_ = State::kInFrame;
                }
                else
                {
                    Reset();
                }
                return true;
            }

            // 尾标记或 CRC 失败: 从下标 1 起找下一个帧头并原地重放
            size_t start = 1;
            while (start < frame_length_ &&
                   frame_buffer_[start] != kFrameHead)
            {
                ++start;
            }
            if (start >= frame_length_)
            {
                Reset();
                return false;
            }

            const size_t remaining = frame_length_ - start;
            std::memmove(frame_buffer_, frame_buffer_ + start, remaining);
            frame_length_ = remaining;
            // 继续循环: 剩余字节可能已构成完整帧, 也可能还差字节
        }
    }

    /**
     * @brief 批量喂入一段字节流, 每解析出一帧调用一次 on_frame
     *
     * @tparam Handler 任意可调用对象(lambda / 函数对象 / 函数指针), 必须能以
     *         (uint8_t type, const uint8_t* payload, uint8_t length) 三个参数调用,
     *         即等价于:
     *             void on_frame(uint8_t type,
     *                           const uint8_t* payload,
     *                           uint8_t length);
     *
     *         - type   : 帧类型字节, 取值同 FrameType(0x01 控制指令 /
     *                    0x02 运动传感 / 0x03 运行状态 / 0x04-0x06 查询与参数);
     *                    发送端发来未知值时原样传入, 不会过滤。
     *         - payload: 指向解析器内部保存的"本帧 payload 副本"的只读指针,
     *                    不含 A5 / type / length / crc16 / 5A; 对已知类型其长度
     *                    就是 sizeof(结构体)。只在该回调执行期间有效, 回调返回后
     *                    不要保存该指针, 下一次 Feed 会覆盖同一块内部缓冲。
     *         - length : payload 字节数, 等于本帧 length 字段(0~255)。
     *
     * @param data     输入字节
     * @param length   字节数
     * @param on_frame 帧回调。只对"帧尾正确且 CRC 校验通过"的完整帧各调用一次,
     *                 按流中先后顺序调用; 噪声、半帧、校验失败的帧都不会触发。
     *                 一次 Feed 调用中可能调用 0 次、1 次或多次。回调应尽快返回
     *                 (例如 memcpy 到本地结构体 / 打印结果), 不要长时间阻塞。
     *                 回调内不得对同一个解析器再次调用 Feed。
     * @return 本次调用成功解析的帧数(等于 on_frame 被调用的次数)
     */
    template <typename Handler>
    size_t Feed(const uint8_t* data, size_t length, Handler&& on_frame)
    {
        if (data == nullptr || length == 0)
        {
            return 0;
        }

        size_t frames = 0;
        for (size_t i = 0; i < length; ++i)
        {
            if (Feed(data[i]))
            {
                ++frames;
                on_frame(type_, payload_, length_);
            }
        }
        return frames;
    }

    /**
     * @brief 最近一次成功解析的帧类型
     */
    uint8_t type() const { return type_; }

    /**
     * @brief 最近一次成功解析的载荷只读视图
     */
    const uint8_t* payload() const { return payload_; }

    /**
     * @brief 最近一次成功解析的载荷长度
     */
    uint8_t length() const { return length_; }

private:
    enum class State : uint8_t
    {
        kWaitHead,  // 等待 0xA5 帧头
        kInFrame,   // 正在收集一帧
    };

    /**
     * @brief 清空当前帧状态, 回到等待帧头
     */
    void Reset()
    {
        frame_length_ = 0;
        state_ = State::kWaitHead;
    }

    // 从帧头开始的原始线上字节
    uint8_t frame_buffer_[kMaxWireSize];
    // frame_buffer_ 中有效字节数
    size_t frame_length_ = 0;
    // 当前状态
    State state_ = State::kWaitHead;
    // 最近一次成功解析的帧类型
    uint8_t type_ = 0;
    // 最近一次成功解析的载荷长度
    uint8_t length_ = 0;
    // 最近一次成功解析的载荷副本, 保证在下一次 Feed 前有效
    uint8_t payload_buffer_[kMaxPayloadSize];
    // 指向 payload_buffer_
    const uint8_t* payload_ = nullptr;
};

} // namespace proto

#endif // STREAM_PARSER_H
