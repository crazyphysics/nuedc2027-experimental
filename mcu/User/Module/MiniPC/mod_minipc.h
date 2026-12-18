/**
 * @file    mod_minipc.h
 * @author  lyh
 * @date    2026-12-19
 * @brief   MiniPC 链路: 通过 USB 串口接收字节流、解析控制指令, 并提供状态上报接口
 *
 * 与 mod_bluetooth 实现互相独立(允许重复代码), 上位机协议沿用 ../shared/Protocol。
 * 串口为 UART3(PB12/PB13, 板载 CH340), 115200 8N1, 中断接收。
 */
#ifndef MOD_MINIPC_H
#define MOD_MINIPC_H

#include "drv_uart.h"
#include "protocol.h"

namespace mod
{

class Minipc
{
public:
    explicit Minipc(drv::Uart &uart);

    Minipc() = delete;
    Minipc &operator=(const Minipc &) = delete;

    // 启动 DMA 接收; 必须在 BSP 初始化完成后调用
    void Init();

    // 主循环轮询 DMA 已接收数据, 由 Task 每轮调用
    void TaskLoop();

    // 最近一次成功解析的控制指令, 未收到过时为全 0
    // linear_velocity: mm/s, angular_velocity: mrad/s
    proto::ControlCommand GetControlCommand() const;

    // 发送一帧运行状态; 内部序列化并用 TransmitAdd 异步发送
    // 上次发送未完成时本次丢弃(不会阻塞)
    void SendOperatingStatus(const proto::OperatingStatus &status);

    // 发送一帧运动传感数据; 内部序列化并用 TransmitAdd 异步发送
    // 上次发送未完成时本次丢弃(不会阻塞)
    void SendMotionSensing(const proto::MotionSensing &data);

    // 一次发送一帧 MotionSensing + 一帧 OperatingStatus（两帧首尾相接）
    // 合成一次异步发送，避免连续调用 TransmitAdd 时第二帧因发送忙被丢弃
    // 上次发送未完成时本次整组丢弃(不会阻塞)
    void SendTelemetry(const proto::MotionSensing &motion,
                       const proto::OperatingStatus &status);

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

    static Minipc *instance_;
    drv::Uart &uart_;
    static constexpr float kAliveTimeoutS = 0.1f;  // 500 ms 无新命令判定离线

    proto::StreamParser parser_{};
    proto::ControlCommand command_{};
    volatile uint32_t command_count_ = 0;  // RX 中断里自增
    uint32_t last_command_count_ = 0;      // 看门狗上次看到的计数
    float alive_s_ = 0.0f;                 // 距上次喂狗的时间
    volatile bool online_ = false;         // 链路是否在线
    float packet_loss_rate_ = 0.0f;        // 占位: 丢包率 0.0 到 1.0
};

} // namespace mod

#endif // MOD_MINIPC_H
