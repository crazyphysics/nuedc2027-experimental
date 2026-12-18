/**
 * @file    mod_bluetooth.cpp
 * @author  lyh
 * @date    2026-11-28
 * @brief   蓝牙链路实现
 */
#include "mod_bluetooth.h"

#include "drv_irq.h"

namespace mod
{

Bluetooth *Bluetooth::instance_ = nullptr;

Bluetooth::Bluetooth(drv::Uart &uart)
    : uart_(uart)
{
    instance_ = this;
}

void Bluetooth::Init()
{
    // 复位解析器与命令缓存
    parser_ = proto::StreamParser{};
    command_ = {};
    command_count_ = 0;
    last_command_count_ = 0;
    alive_s_ = 0.0f;
    online_ = false;

    uart_.SetRxCallback(OnUartRx);
    uart_.Init(drv::Uart::Mode::Interrupt, drv::Uart::Mode::Interrupt);
    uart_.SetRxModeInterrupt(1);
}

void Bluetooth::OnUartRx(uint8_t *data, uint16_t length)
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

void Bluetooth::SendOperatingStatus(const proto::OperatingStatus &status)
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

void Bluetooth::SendMotionSensing(const proto::MotionSensing &data)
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

proto::ControlCommand Bluetooth::GetControlCommand() const
{
    proto::ControlCommand command;

    {
        // command_ 在 UART 中断上下文更新, 读取时短暂关中断避免撕裂
        drv::IrqGuard guard;
        command = command_;
    }

    return command;
}

void Bluetooth::TimerAliveCallback(float dt_s)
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

bool Bluetooth::IsOnline() const
{
    return online_;
}

float Bluetooth::GetPacketLossRate() const
{
    return packet_loss_rate_;
}

} // namespace mod
