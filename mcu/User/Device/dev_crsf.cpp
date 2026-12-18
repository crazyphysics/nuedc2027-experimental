/**
 * @file    dev_crsf.cpp
 * @author  tu
 * @date    2026-12-15
 * @brief   CRSF 协议解析实现 (RadioMaster Pocket / ELRS 接收机)
 */
#include "dev_crsf.h"

#include "alg_math.h"
#include "drv_irq.h"

namespace
{

// CRSF CRC8 (多项式 0xD5) 查找表
constexpr uint8_t kCrc8Table[256] = {
    0x00, 0xD5, 0x7F, 0xAA, 0xFE, 0x2B, 0x81, 0x54, 0x29, 0xFC, 0x56, 0x83, 0xD7, 0x02, 0xA8, 0x7D,
    0x52, 0x87, 0x2D, 0xF8, 0xAC, 0x79, 0xD3, 0x06, 0x7B, 0xAE, 0x04, 0xD1, 0x85, 0x50, 0xFA, 0x2F,
    0xA4, 0x71, 0xDB, 0x0E, 0x5A, 0x8F, 0x25, 0xF0, 0x8D, 0x58, 0xF2, 0x27, 0x73, 0xA6, 0x0C, 0xD9,
    0xF6, 0x23, 0x89, 0x5C, 0x08, 0xDD, 0x77, 0xA2, 0xDF, 0x0A, 0xA0, 0x75, 0x21, 0xF4, 0x5E, 0x8B,
    0x9D, 0x48, 0xE2, 0x37, 0x63, 0xB6, 0x1C, 0xC9, 0xB4, 0x61, 0xCB, 0x1E, 0x4A, 0x9F, 0x35, 0xE0,
    0xCF, 0x1A, 0xB0, 0x65, 0x31, 0xE4, 0x4E, 0x9B, 0xE6, 0x33, 0x99, 0x4C, 0x18, 0xCD, 0x67, 0xB2,
    0x39, 0xEC, 0x46, 0x93, 0xC7, 0x12, 0xB8, 0x6D, 0x10, 0xC5, 0x6F, 0xBA, 0xEE, 0x3B, 0x91, 0x44,
    0x6B, 0xBE, 0x14, 0xC1, 0x95, 0x40, 0xEA, 0x3F, 0x42, 0x97, 0x3D, 0xE8, 0xBC, 0x69, 0xC3, 0x16,
    0xEF, 0x3A, 0x90, 0x45, 0x11, 0xC4, 0x6E, 0xBB, 0xC6, 0x13, 0xB9, 0x6C, 0x38, 0xED, 0x47, 0x92,
    0xBD, 0x68, 0xC2, 0x17, 0x43, 0x96, 0x3C, 0xE9, 0x94, 0x41, 0xEB, 0x3E, 0x6A, 0xBF, 0x15, 0xC0,
    0x4B, 0x9E, 0x34, 0xE1, 0xB5, 0x60, 0xCA, 0x1F, 0x62, 0xB7, 0x1D, 0xC8, 0x9C, 0x49, 0xE3, 0x36,
    0x19, 0xCC, 0x66, 0xB3, 0xE7, 0x32, 0x98, 0x4D, 0x30, 0xE5, 0x4F, 0x9A, 0xCE, 0x1B, 0xB1, 0x64,
    0x72, 0xA7, 0x0D, 0xD8, 0x8C, 0x59, 0xF3, 0x26, 0x5B, 0x8E, 0x24, 0xF1, 0xA5, 0x70, 0xDA, 0x0F,
    0x20, 0xF5, 0x5F, 0x8A, 0xDE, 0x0B, 0xA1, 0x74, 0x09, 0xDC, 0x76, 0xA3, 0xF7, 0x22, 0x88, 0x5D,
    0xD6, 0x03, 0xA9, 0x7C, 0x28, 0xFD, 0x57, 0x82, 0xFF, 0x2A, 0x80, 0x55, 0x01, 0xD4, 0x7E, 0xAB,
    0x84, 0x51, 0xFB, 0x2E, 0x7A, 0xAF, 0x05, 0xD0, 0xAD, 0x78, 0xD2, 0x07, 0x53, 0x86, 0x2C, 0xF9,
};

} // namespace

namespace dev
{

Crsf *Crsf::instance_ = nullptr;

Crsf::Crsf(drv::Uart &uart)
    : uart_(uart)
{
    // drv::Uart 的接收回调不带上下文, 这里只允许一个实例
    instance_ = this;
}

void Crsf::Init()
{
    rx_len_ = 0;
    frame_count_ = 0;
    last_frame_count_ = 0;
    status_ = Status::kDisabled;
    ResetData();

    uart_.SetRxCallback(OnUartRx);
    uart_.Init(drv::Uart::Mode::Interrupt, drv::Uart::Mode::Interrupt);
    uart_.SetRxModeInterrupt(1);
}

void Crsf::TimerAliveCallback()
{
    const uint32_t count = frame_count_;

    if (count != last_frame_count_)
    {
        // 50 ms 内有有效帧: 喂狗
        last_frame_count_ = count;
        status_ = Status::kEnabled;
        return;
    }

    status_ = Status::kDisabled;
    InvalidateData();
}

Crsf::Data Crsf::GetData() const
{
    drv::IrqGuard guard;
    return data_;
}

void Crsf::OnUartRx(uint8_t *data, uint16_t length)
{
    if (instance_ == nullptr)
    {
        return;
    }

    instance_->Feed(data, length);
}

// ---------------------------------------------------------------------------
// 拼帧
// ---------------------------------------------------------------------------

void Crsf::Feed(const uint8_t *data, uint16_t length)
{
    for (uint16_t i = 0; i < length; ++i)
    {
        FeedByte(data[i]);
    }
}

void Crsf::FeedByte(uint8_t byte)
{
    if (rx_len_ >= kMaxFrameSize)
    {
        rx_len_ = 0;
    }

    rx_buf_[rx_len_++] = byte;

    // 从缓冲头部尽量提取完整帧, 不合法就丢一个字节重新同步
    while (rx_len_ > 0)
    {
        if (rx_buf_[0] != kFrameHeader)
        {
            DropFront();
            continue;
        }

        if (rx_len_ < 2)
        {
            break;
        }

        const uint8_t length = rx_buf_[1];
        if (length < kFrameMinLength || length > kFrameMaxLength)
        {
            DropFront();
            continue;
        }

        const uint8_t total = static_cast<uint8_t>(length + 2);
        if (rx_len_ < total)
        {
            break;
        }

        if (ValidateFrame(rx_buf_))
        {
            HandleFrame(rx_buf_);
            rx_len_ -= total;
            for (uint8_t i = 0; i < rx_len_; ++i)
            {
                rx_buf_[i] = rx_buf_[total + i];
            }
        }
        else
        {
            DropFront();
        }
    }
}

void Crsf::DropFront()
{
    if (rx_len_ == 0)
    {
        return;
    }

    --rx_len_;
    for (uint8_t i = 0; i < rx_len_; ++i)
    {
        rx_buf_[i] = rx_buf_[i + 1];
    }
}

bool Crsf::ValidateFrame(const uint8_t *frame) const
{
    const uint8_t length = frame[1];
    if (length < kFrameMinLength || length > kFrameMaxLength)
    {
        return false;
    }

    const uint8_t crc_calc = CalculateCrc8(&frame[2], length - 1);
    const uint8_t crc_recv = frame[1 + length];
    return crc_calc == crc_recv;
}

void Crsf::HandleFrame(const uint8_t *frame)
{
    const uint8_t length = frame[1];
    const uint8_t type = frame[2];
    const uint8_t *payload = &frame[3];

    if (type == kFrameTypeChannelsPacked)
    {
        // 原始通道值
        for (uint8_t i = 0; i < kMaxChannels; ++i)
        {
            data_.channel[i] = ExtractChannel(payload, i);
        }

        // 摇杆: 通道 1~4
        data_.right_x = NormalizeStick(data_.channel[kChRightX - 1]);
        data_.right_y = NormalizeStick(data_.channel[kChRightY - 1]);
        data_.left_y = NormalizeStick(data_.channel[kChLeftY - 1]);
        data_.left_x = NormalizeStick(data_.channel[kChLeftX - 1]);

        // 开关: 通道 5~9
        data_.sa = DecodeSwitch(data_.channel[kChSa - 1]);
        data_.sb = DecodeSwitch(data_.channel[kChSb - 1]);
        data_.sc = DecodeSwitch(data_.channel[kChSc - 1]);
        data_.sd = DecodeSwitch(data_.channel[kChSd - 1]);
        data_.se = DecodeSwitch(data_.channel[kChSe - 1]);

        // 滑块: 通道 10
        data_.s1 = NormalizeSlider(data_.channel[kChS1 - 1]);

        data_.failsafe = false;
    }
    else if (type == kFrameTypeLinkStatistics)
    {
        if (length >= 11)
        {
            data_.rssi = payload[0];
            data_.link_quality = payload[2];
            data_.snr = static_cast<int8_t>(payload[3]);
        }
    }
    // 心跳包忽略

    JudgeUpdate();
    ++frame_count_;
}

void Crsf::JudgeUpdate()
{
    // 仅检测摇杆和 SA~SD 的变化
    if (pre_data_.right_x == data_.right_x &&
        pre_data_.right_y == data_.right_y &&
        pre_data_.left_x == data_.left_x &&
        pre_data_.left_y == data_.left_y &&
        pre_data_.sa == data_.sa &&
        pre_data_.sb == data_.sb &&
        pre_data_.sc == data_.sc &&
        pre_data_.sd == data_.sd)
    {
        update_status_ = false;
    }
    else
    {
        update_status_ = true;
    }

    pre_data_ = data_;
}

void Crsf::ResetData()
{
    data_ = Data{};
    pre_data_ = Data{};
    update_status_ = false;
}

void Crsf::InvalidateData()
{
    drv::IrqGuard guard;
    data_ = Data{};
    update_status_ = false;
    data_.failsafe = true;
}

// ---------------------------------------------------------------------------
// 解码辅助
// ---------------------------------------------------------------------------

uint8_t Crsf::CalculateCrc8(const uint8_t *data, uint8_t length)
{
    uint8_t crc = 0;
    for (uint8_t i = 0; i < length; ++i)
    {
        crc = kCrc8Table[crc ^ data[i]];
    }
    return crc;
}

uint16_t Crsf::ExtractChannel(const uint8_t *payload, uint8_t channel_index)
{
    const uint32_t bit_index = static_cast<uint32_t>(channel_index) * 11U;
    const uint32_t byte_index = bit_index / 8U;
    const uint32_t shift = bit_index % 8U;
    const uint32_t packed = static_cast<uint32_t>(payload[byte_index]) |
                            (static_cast<uint32_t>(payload[byte_index + 1U]) << 8U) |
                            (static_cast<uint32_t>(payload[byte_index + 2U]) << 16U);
    return static_cast<uint16_t>((packed >> shift) & 0x07FFU);
}

float Crsf::NormalizeStick(uint16_t value)
{
    if (value < kChannelMin || value > kChannelMax)
    {
        return 0.0f;
    }

    float normalized = (static_cast<float>(value) - kChannelMid) /
                       (kChannelMax - kChannelMin) * 2.0f;
    alg::MathClamp(normalized, -1.0f, 1.0f);
    return normalized;
}

float Crsf::NormalizeSlider(uint16_t value)
{
    if (value < kChannelMin || value > kChannelMax)
    {
        return 0.0f;
    }

    float normalized = (static_cast<float>(value) - kChannelMin) /
                       (kChannelMax - kChannelMin) * 2.0f - 1.0f;
    alg::MathClamp(normalized, -1.0f, 1.0f);
    return normalized * 100.0f;
}

Crsf::SwitchPosition Crsf::DecodeSwitch(uint16_t value)
{
    if (value < kSwitchLowThreshold)
    {
        return SwitchPosition::kLow;
    }
    if (value < kSwitchMidThreshold)
    {
        return SwitchPosition::kMiddle;
    }
    return SwitchPosition::kHigh;
}

} // namespace dev
