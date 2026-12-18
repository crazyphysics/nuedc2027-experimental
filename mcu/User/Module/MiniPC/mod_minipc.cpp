/**
 * @file    mod_minipc.cpp
 * @author  lyh
 * @date    2026-12-19
 * @brief   MiniPC 链路实现 (USB 串口 UART3)
 */
#include "mod_minipc.h"

#include "drv_irq.h"

namespace mod
{

Minipc *Minipc::instance_ = nullptr;

Minipc::Minipc(drv::Uart &uart)
    : uart_(uart)
{
    instance_ = this;
}

void Minipc::Init()
{
    // 复位解析器与命令缓存
    parser_ = proto::StreamParser{};
    command_ = {};
    command_count_ = 0;
    last_command_count_ = 0;
    alive_s_ = 0.0f;
    online_ = false;

    uart_.SetRxCallback(OnUartRx);
    // UART3 收发均走 DMA: CH3 发送, CH2 接收, 由 SysConfig 固定分配
    uart_.SetDmaChannels(DMA_CH3_CHAN_ID, DMA_CH2_CHAN_ID);
    uart_.Init(drv::Uart::Mode::DMA, drv::Uart::Mode::DMA);
    uart_.SetRxModeDma();
}

void Minipc::TaskLoop()
{
    uart_.PollDmaRx();
}

void Minipc::OnUartRx(uint8_t *data, uint16_t length)
{
    if (instance_ == nullptr)
    {
        return;
    }

    instance_->parser_.Feed(
        data, length,
        [](uint8_t type, const uint8_t *payload, uint8_t payload_length)
        {
            if (static_cast<proto::FrameType>(type) !=
                proto::FrameType::kControlCommand)
            {
                return;
            }

            proto::ControlCommand command{};
            if (proto::DeserializePayload(payload, payload_length, &command))
            {
                instance_->command_ = command;
                ++instance_->command_count_;
            }
        });
}

void Minipc::SendOperatingStatus(const proto::OperatingStatus &status)
{
    uint8_t frame[proto::kMaxFrameSize];

    const size_t length = proto::SerializeFrame(
        proto::FrameType::kOperatingStatus, status, frame, sizeof(frame));
    if (length == 0)
    {
        return;
    }

    // TransmitAdd 会拷贝到内部缓冲, frame 可以放在栈上
    uart_.TransmitAdd(frame, static_cast<uint16_t>(length));
}

void Minipc::SendMotionSensing(const proto::MotionSensing &data)
{
    uint8_t frame[proto::kMaxFrameSize];

    const size_t length = proto::SerializeFrame(
        proto::FrameType::kMotionSensing, data, frame, sizeof(frame));
    if (length == 0)
    {
        return;
    }

    uart_.TransmitAdd(frame, static_cast<uint16_t>(length));
}

void Minipc::SendTelemetry(const proto::MotionSensing &motion,
                           const proto::OperatingStatus &status)
{
    // 两帧实际线上长度 = 各自 payload + 原始帧开销 + 帧头帧尾
    constexpr size_t kTelemetrySize =
        sizeof(proto::MotionSensing) + proto::kFrameOverhead + proto::kDelimiterOverhead +
        sizeof(proto::OperatingStatus) + proto::kFrameOverhead + proto::kDelimiterOverhead;
    uint8_t frames[kTelemetrySize];

    const size_t motion_length = proto::SerializeFrame(
        proto::FrameType::kMotionSensing, motion, frames, sizeof(frames));
    if (motion_length == 0)
    {
        return;
    }

    const size_t status_length = proto::SerializeFrame(
        proto::FrameType::kOperatingStatus, status,
        frames + motion_length, sizeof(frames) - motion_length);
    if (status_length == 0)
    {
        return;
    }

    // TransmitAdd 会拷贝到内部缓冲, frames 可以放在栈上
    uart_.TransmitAdd(frames, static_cast<uint16_t>(motion_length + status_length));
}

proto::ControlCommand Minipc::GetControlCommand() const
{
    proto::ControlCommand command;

    {
        // command_ 在 UART 中断上下文更新, 读取时短暂关中断避免撕裂
        drv::IrqGuard guard;
        command = command_;
    }

    return command;
}

void Minipc::TimerAliveCallback(float dt_s)
{
    const uint32_t count = command_count_;

    if (count != last_command_count_)
    {
        // 有新命令: 喂狗
        last_command_count_ = count;
        alive_s_ = 0.0f;
        online_ = true;
        return;
    }

    if (dt_s <= 0.0f)
    {
        return;
    }

    alive_s_ += dt_s;
    if (alive_s_ > kAliveTimeoutS)
    {
        online_ = false;
    }
}

bool Minipc::IsOnline() const
{
    return online_;
}

float Minipc::GetPacketLossRate() const
{
    return packet_loss_rate_;
}

} // namespace mod
