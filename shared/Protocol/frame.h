/**
* @file frame.h
* @author lyh
* @date 2026-11-02
* @brief 帧格式定义与原始帧 / 线上帧的编解码
*
* 原始帧: | type(1B) | length(1B) | payload(length B) | crc16 LE(2B) |
* 线上帧: | 0xA5 | 原始帧 | 0x5A |
*
* CRC-16/MODBUS 覆盖原始帧的 type + length + payload。
* 线上帧不做任何转义, 接收端靠 length 字段界定帧体。
*/
#ifndef FRAME_H
#define FRAME_H

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

#include "crc.h"

namespace proto
{

// 帧头 / 帧尾标记字节
constexpr uint8_t kFrameHead = 0xA5;
constexpr uint8_t kFrameTail = 0x5A;

// payload 最大长度
constexpr size_t kMaxPayloadSize = 255;
// 原始帧固定开销: type + length + crc16
constexpr size_t kFrameOverhead = 4;
// 原始帧最大长度
constexpr size_t kMaxFrameSize = kMaxPayloadSize + kFrameOverhead;
// 帧头 + 帧尾
constexpr size_t kDelimiterOverhead = 2;
// 线上帧最大长度
constexpr size_t kMaxWireSize = kMaxFrameSize + kDelimiterOverhead;

// 线上格式与结构体 memcpy 均要求小端
#if defined(__BYTE_ORDER__) && defined(__ORDER_LITTLE_ENDIAN__)
static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__,
              "proto wire format and struct memcpy require little-endian");
#endif

/**
 * @brief 帧类型, 1B
 */
enum class FrameType : uint8_t
{
    kControlCommand  = 0x01,  // 下行: 控制指令 (4 B)
    kMotionSensing   = 0x02,  // 上行: 运动传感 (16 B)
    kOperatingStatus = 0x03,  // 上行: 运行状态 (8 B)
    kQueryRequest    = 0x04,  // 下行: 查询请求 (载荷待定)
    kQueryResponse   = 0x05,  // 上行: 查询应答 (载荷待定)
    kParamSetter     = 0x06,  // 下行: 参数设置 (载荷待定)
    kLedTest         = 0x07,  // 下行: 点灯测试
};

/**
 * @brief 构造原始帧(不含帧头帧尾)
 *
 * @param type         帧类型
 * @param payload      载荷数据, length 为 0 时可为 nullptr
 * @param length       载荷字节数
 * @param out          输出缓冲
 * @param out_capacity 输出缓冲容量
 * @return 原始帧总长度; 参数非法或容量不足返回 0
 */
inline size_t PackFrame(uint8_t type, const uint8_t* payload, uint8_t length,
                        uint8_t* out, size_t out_capacity)
{
    if (out == nullptr)
    {
        return 0;
    }
    if (length != 0 && payload == nullptr)
    {
        return 0;
    }

    const size_t payload_length = static_cast<size_t>(length);
    const size_t required = kFrameOverhead + payload_length;
    if (out_capacity < required)
    {
        return 0;
    }

    out[0] = type;
    out[1] = length;
    if (payload_length != 0)
    {
        std::memcpy(out + 2, payload, payload_length);
    }

    const uint16_t crc = Crc16Modbus::Calculate(out, payload_length + 2);
    out[2 + payload_length] = static_cast<uint8_t>(crc & 0xFFu);
    out[3 + payload_length] = static_cast<uint8_t>(crc >> 8);

    return required;
}

/**
 * @brief 校验并拆解原始帧
 *
 * @param frame        原始帧首地址
 * @param frame_length 原始帧长度
 * @param type         输出: 帧类型
 * @param payload      输出: 指向 frame 内部载荷的只读视图, 用于紧接着 memcpy
 * @param length       输出: 载荷字节数
 * @return 校验通过返回 true; 仅成功时才写输出参数
 */
inline bool UnpackFrame(const uint8_t* frame, size_t frame_length,
                        uint8_t* type, const uint8_t** payload, uint8_t* length)
{
    if (frame == nullptr || type == nullptr || payload == nullptr ||
        length == nullptr)
    {
        return false;
    }
    if (frame_length < kFrameOverhead)
    {
        return false;
    }

    const uint8_t payload_length = frame[1];
    if (static_cast<size_t>(payload_length) != frame_length - kFrameOverhead)
    {
        return false;
    }

    const uint16_t expected =
        Crc16Modbus::Calculate(frame, static_cast<size_t>(payload_length) + 2);
    const uint16_t received =
        static_cast<uint16_t>(frame[2 + payload_length]) |
        (static_cast<uint16_t>(frame[3 + payload_length]) << 8);
    if (expected != received)
    {
        return false;
    }

    *type = frame[0];
    *payload = frame + 2;
    *length = payload_length;
    return true;
}

/**
 * @brief 原始帧 → 线上帧(追加 0xA5 帧头与 0x5A 帧尾)
 *
 * @param frame        原始帧首地址
 * @param frame_length 原始帧长度, 必须在 [kFrameOverhead, kMaxFrameSize]
 * @param out          输出缓冲
 * @param out_capacity 输出缓冲容量
 * @return 线上帧总长度; 参数非法或容量不足返回 0
 */
inline size_t EncodeFrame(const uint8_t* frame, size_t frame_length,
                          uint8_t* out, size_t out_capacity)
{
    if (frame == nullptr || out == nullptr)
    {
        return 0;
    }
    if (frame_length < kFrameOverhead || frame_length > kMaxFrameSize)
    {
        return 0;
    }

    const size_t required = frame_length + kDelimiterOverhead;
    if (out_capacity < required)
    {
        return 0;
    }

    out[0] = kFrameHead;
    std::memcpy(out + 1, frame, frame_length);
    out[frame_length + 1] = kFrameTail;

    return required;
}

/**
 * @brief 业务结构体 → 完整线上帧
 *
 * @tparam T 业务载荷结构体类型, 即 payload.h 中按 1 字节对齐定义的结构体,
 *           如 ControlCommand / MotionSensing / OperatingStatus;
 *           必须 trivially copyable 且 sizeof(T) <= kMaxPayloadSize
 * @param type         帧类型, 应与 T 对应(本函数不检查, 由调用方保证)
 * @param message      业务结构体实例; 其内存字节被原样 memcpy 当作 payload
 * @param out          输出缓冲; 需至少 6 + sizeof(T) 字节
 * @param out_capacity 输出缓冲容量
 * @return 完整线上帧长度(含 A5/5A, = 6 + sizeof(T)); 失败返回 0
 *
 * @note 输出已经是可直接发送的线上帧, 不要再套 PackFrame / EncodeFrame。
 */
template <typename T>
size_t SerializeFrame(FrameType type, const T& message,
                      uint8_t* out, size_t out_capacity)
{
    static_assert(std::is_trivially_copyable<T>::value,
                  "SerializeFrame<T>: T must be trivially copyable");
    static_assert(sizeof(T) <= kMaxPayloadSize,
                  "SerializeFrame<T>: sizeof(T) must be <= 255");

    if (out == nullptr)
    {
        return 0;
    }

    // 原始帧长度 = kFrameOverhead + sizeof(T), 不按最大帧长分配以节省调用方栈空间
    uint8_t frame[kFrameOverhead + sizeof(T)];
    const size_t frame_size = PackFrame(
        static_cast<uint8_t>(type),
        reinterpret_cast<const uint8_t*>(&message),
        static_cast<uint8_t>(sizeof(T)),
        frame, sizeof(frame));
    if (frame_size == 0)
    {
        return 0;
    }

    return EncodeFrame(frame, frame_size, out, out_capacity);
}

/**
 * @brief payload → 业务结构体, 长度必须严格等于 sizeof(T)
 *
 * @tparam T 业务载荷结构体类型, 即 payload.h 中按 1 字节对齐定义的结构体,
 *           如 ControlCommand / MotionSensing / OperatingStatus;
 *           必须 trivially copyable 且 sizeof(T) <= kMaxPayloadSize
 * @param payload 载荷首地址, 即 StreamParser::payload() 或 UnpackFrame 输出的
 *                *payload; 指向帧内的 payload 字节, 不含 A5/5A, 也不含
 *                type / length / crc16
 * @param length  载荷字节数, 必须严格等于 sizeof(T)
 * @param message 输出: 调用方提供的本地结构体实例地址, 例如
 *                ControlCommand cmd{} 后传 &cmd; 成功时其内存被 payload 覆盖
 * @return 长度匹配返回 true; 否则不修改 message
 */
template <typename T>
bool DeserializePayload(const uint8_t* payload, uint8_t length, T* message)
{
    static_assert(std::is_trivially_copyable<T>::value,
                  "DeserializePayload<T>: T must be trivially copyable");
    static_assert(sizeof(T) <= kMaxPayloadSize,
                  "DeserializePayload<T>: sizeof(T) must be <= 255");

    if (payload == nullptr || message == nullptr)
    {
        return false;
    }
    if (static_cast<size_t>(length) != sizeof(T))
    {
        return false;
    }

    std::memcpy(message, payload, sizeof(T));
    return true;
}

} // namespace proto

#endif // FRAME_H
