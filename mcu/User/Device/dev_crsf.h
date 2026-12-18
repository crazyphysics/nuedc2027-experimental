/**
 * @file    dev_crsf.h
 * @author  tu
 * @date    2026-12-15
 * @brief   CRSF 协议解析 (RadioMaster Pocket / ELRS 接收机)
 *
 * 通过 drv::Uart 中断接收逐字节馈入, 内部完成拼帧与 CRC8 校验。
 * 解析结果通过 GetData() 取副本; 链路超时由外部每 50 ms 调用
 * TimerAliveCallback() 维护。
 *
 * 注意: CRSF 串口波特率为 420000 8N1, 需要在 SysConfig 里把对应 UART 配好。
 * 全工程只允许一个实例(drv::Uart 的接收回调不带上下文)。
 */
#ifndef DEV_CRSF_H
#define DEV_CRSF_H

#include <cstdint>

#include "drv_uart.h"

namespace dev
{

class Crsf
{
public:
    // 通道编号, 从 1 开始
    static constexpr uint8_t kChRightX = 1;   // 右摇杆 X
    static constexpr uint8_t kChRightY = 2;   // 右摇杆 Y
    static constexpr uint8_t kChLeftY = 3;    // 左摇杆 Y
    static constexpr uint8_t kChLeftX = 4;    // 左摇杆 X
    static constexpr uint8_t kChSa = 5;       // 开关 A
    static constexpr uint8_t kChSb = 6;       // 开关 B (三档)
    static constexpr uint8_t kChSc = 7;       // 开关 C (三档)
    static constexpr uint8_t kChSd = 8;       // 开关 D
    static constexpr uint8_t kChSe = 9;       // 开关 E
    static constexpr uint8_t kChS1 = 10;      // 滑块 S1

    // 协议常量
    static constexpr uint8_t kFrameHeader = 0xC8;             // 飞控地址
    static constexpr uint8_t kMaxChannels = 16;               // 目前只用到前 10 个
    static constexpr uint8_t kFrameMinLength = 2;             // Length 字段最小值
    static constexpr uint8_t kFrameMaxLength = 62;            // Length 字段最大值
    static constexpr uint8_t kMaxFrameSize = kFrameMaxLength + 2;  // 含头字节

    // 帧类型
    static constexpr uint8_t kFrameTypeChannelsPacked = 0x16;
    static constexpr uint8_t kFrameTypeLinkStatistics = 0x14;
    static constexpr uint8_t kFrameTypeHeartbeat = 0x0B;

    // 通道值范围
    static constexpr uint16_t kChannelMin = 172;
    static constexpr uint16_t kChannelMid = 992;
    static constexpr uint16_t kChannelMax = 1811;

    // 开关阈值(动态计算)
    static constexpr uint16_t kSwitchLowThreshold = (kChannelMin + kChannelMid) / 2;
    static constexpr uint16_t kSwitchMidThreshold = (kChannelMid + kChannelMax) / 2;

    // 链路状态
    enum class Status : uint8_t
    {
        kDisabled = 0,
        kEnabled,
    };

    // 开关档位
    enum class SwitchPosition : uint8_t
    {
        kLow = 0,
        kMiddle,
        kHigh,
    };

    // 解析结果
    struct Data
    {
        float right_x = 0.0f;   // 右摇杆 X, -1 ~ +1
        float right_y = 0.0f;   // 右摇杆 Y, -1 ~ +1
        float left_x = 0.0f;    // 左摇杆 X, -1 ~ +1
        float left_y = 0.0f;    // 左摇杆 Y, -1 ~ +1

        SwitchPosition sa = SwitchPosition::kLow;   // 开关 A
        SwitchPosition sb = SwitchPosition::kLow;   // 开关 B, 三档
        SwitchPosition sc = SwitchPosition::kLow;   // 开关 C, 三档
        SwitchPosition sd = SwitchPosition::kLow;   // 开关 D
        SwitchPosition se = SwitchPosition::kLow;   // 开关 E

        float s1 = 0.0f;                        // 滑块 S1, -100 ~ +100
        uint16_t channel[kMaxChannels] = {};    // 原始通道值

        uint8_t rssi = 0;          // 信号强度
        uint8_t link_quality = 0;  // 链路质量
        int8_t snr = 0;            // 信噪比
        bool failsafe = false;     // 是否失联
    };

    /**
     * @brief 构造: 绑定串口
     * @param uart 接收机所在的串口, 波特率需为 420000 8N1
     */
    explicit Crsf(drv::Uart &uart);

    Crsf() = delete;
    Crsf(const Crsf &) = delete;
    Crsf &operator=(const Crsf &) = delete;

    // 复位解析状态并启动中断接收
    void Init();

    // 每 50 ms 调用一次; 该周期内没有收到有效帧则判定离线并置 failsafe
    void TimerAliveCallback();

    Status GetStatus() const { return status_; }
    bool IsUpdated() const { return update_status_; }

    // 取最近一次解析结果的副本, 可在主循环/定时回调里安全调用
    Data GetData() const;

private:
    static void OnUartRx(uint8_t *data, uint16_t length);

    // 逐字节拼帧并处理完整帧
    void Feed(const uint8_t *data, uint16_t length);
    void FeedByte(uint8_t byte);
    void DropFront();
    bool ValidateFrame(const uint8_t *frame) const;
    void HandleFrame(const uint8_t *frame);
    void JudgeUpdate();
    void ResetData();
    void InvalidateData();

    static uint8_t CalculateCrc8(const uint8_t *data, uint8_t length);
    static uint16_t ExtractChannel(const uint8_t *payload, uint8_t channel_index);
    static float NormalizeStick(uint16_t value);
    static float NormalizeSlider(uint16_t value);
    static SwitchPosition DecodeSwitch(uint16_t value);

    // 单实例: drv::Uart 的接收回调不带上下文
    static Crsf *instance_;

    drv::Uart &uart_;

    uint8_t rx_buf_[kMaxFrameSize] = {};   // 拼帧缓冲
    uint8_t rx_len_ = 0;

    Data data_{};       // 中断上下文更新
    Data pre_data_{};   // 上一帧, 用于判断变化

    volatile uint32_t frame_count_ = 0;     // 有效帧计数, 接收中断里自增
    uint32_t last_frame_count_ = 0;         // 看门狗上次看到的计数

    volatile Status status_ = Status::kDisabled;
    volatile bool update_status_ = false;
};

} // namespace dev

#endif // DEV_CRSF_H
