/**
 * @file    mod_bluetooth.h
 * @author  lyh
 * @date    2026-11-28
 * @brief   蓝牙链路: 接收字节流、解析控制指令, 并提供状态上报接口
 */
#ifndef MOD_BLUETOOTH_H
#define MOD_BLUETOOTH_H

#include "drv_uart.h"
#include "protocol.h"

namespace mod
{

class Bluetooth
{
public:
    explicit Bluetooth(drv::Uart &uart);

    Bluetooth() = delete;
    Bluetooth &operator=(const Bluetooth &) = delete;

    // 启动 DMA 接收; 必须在 BSP 完成 uart_ble 的 DMA 通道配置后调用
    void Init();

    // 最近一次成功解析的控制指令, 未收到过时为全 0
    // linear_velocity: mm/s, angular_velocity: mrad/s
    proto::ControlCommand GetControlCommand() const;

    // 发送一帧运行状态; 内部序列化并用 TransmitAdd 异步发送
    // 上次发送未完成时本次丢弃(不会阻塞)
    void SendOperatingStatus(const proto::OperatingStatus &status);

    // 发送一帧运动传感数据; 内部序列化并用 TransmitAdd 异步发送
    // 上次发送未完成时本次丢弃(不会阻塞)
    void SendMotionSensing(const proto::MotionSensing &data);

    // 定时存活回调, 由外部按自己的周期调用
    // dt_s: 距上次调用的时间, 单位秒
    // 成功解析 ControlCommand 视为喂狗; 超过 kAliveTimeoutS 没有新命令则判定离线
    void TimerAliveCallback(float dt_s);

    // 链路是否在线, 由 TimerAliveCallback() 维护
    bool IsOnline() const;

    // 占位: 丢包率, 本次不实现统计
    float GetPacketLossRate() const;

private:
    static void OnUartRx(uint8_t *data, uint16_t length);

    static Bluetooth *instance_;
    drv::Uart &uart_;
    static constexpr float kAliveTimeoutS = 0.5f;  // 500 ms 无新命令判定离线

    proto::StreamParser parser_{};
    proto::ControlCommand command_{};
    volatile uint32_t command_count_ = 0;  // RX 中断里自增
    uint32_t last_command_count_ = 0;      // 看门狗上次看到的计数
    float alive_s_ = 0.0f;                 // 距上次喂狗的时间
    volatile bool online_ = false;         // 链路是否在线
    float packet_loss_rate_ = 0.0f;        // 占位: 丢包率 0.0 到 1.0
};

} // namespace mod

#endif // MOD_BLUETOOTH_H
