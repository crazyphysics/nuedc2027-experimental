/**
 * @file drv_uart.h
 * @author lyh
 * @date 2026-11-20
 * @brief UART 驱动: 轮询 / 中断 / DMA 三种收发模式, 接口与 STM32 版一致
 *
 * MSPM0 侧的类型替换:
 *   UART_HandleTypeDef*  ->  UART_Regs*(如 UART_COMM_INST)
 *   HAL 状态返回值       ->  仍用 uint8_t, 数值与 HAL 一致(0=OK, 1=ERROR, 2=BUSY, 3=TIMEOUT)
 *
 * DMA 通道在 MSPM0 上由 SysConfig 固定分配, 驱动无法自动推断, 使用 DMA 模式前
 * 必须先调用 SetDmaChannels(tx_ch, rx_ch); 未配置的通道传 0xFF。
 */
#ifndef DRV_UART_H
#define DRV_UART_H

#include "ti_msp_dl_config.h"

#define UART_RX_BUF_SIZE        256

namespace drv
{

class Uart
{
public:
    //
    // rx_data 指向内部单缓冲 rx_buf_，仅在本次回调调用期间有效；
    // 回调返回后会立即重新挂起接收，rx_buf_ 内容随时可能被下一帧数据覆盖。
    // 因此回调必须在返回前用完或拷贝走数据，不能保存 rx_data 指针留待以后读取。
    using RxCallback = void (*)(uint8_t *rx_data, uint16_t len);

    enum class Mode
    {
        Polling,
        Interrupt,
        DMA,
    };

    // 返回值沿用 HAL_StatusTypeDef 的数值
    static constexpr uint8_t kOk = 0;
    static constexpr uint8_t kError = 1;
    static constexpr uint8_t kBusy = 2;
    static constexpr uint8_t kTimeout = 3;

    // 未配置的 DMA 通道
    static constexpr uint8_t kNoChannel = 0xFF;

    explicit Uart(UART_Regs *huart)
        : huart_(huart)
    {
        RegisterInstance(huart, this);
    }

    Uart() = delete;
    Uart(const Uart &) = delete;

    /**
     * @brief 指定 DMA 通道(由 SysConfig 分配)
     * @param tx_ch 发送 DMA 通道号, 0xFF 表示没有
     * @param rx_ch 接收 DMA 通道号, 0xFF 表示没有
     */
    void SetDmaChannels(uint8_t tx_ch, uint8_t rx_ch)
    {
        tx_dma_ch_ = tx_ch;
        rx_dma_ch_ = rx_ch;
    }

    /**
     * @brief 仅记录收发模式, 不启动任何硬件动作
     * @warning DMA / 中断接收必须再调用 SetRxModeDma() / SetRxModeInterrupt() 才会真正开启
     */
    void Init(Mode tx_mode, Mode rx_mode);

    void SetTxMode(Mode tx_mode) { tx_mode_ = tx_mode; }

    void SetRxModePolling();
    uint8_t SetRxModeDma();
    uint8_t SetRxModeInterrupt(uint16_t bytes);

    // DMA 接收轮询: 取走 DMA 已搬运的字节并回调, 然后重新挂起接收
    // 由主循环周期调用; 非 DMA 模式无动作
    void PollDmaRx();
    void SetRxCallback(RxCallback rx_callback) { rx_callback_ = rx_callback; }

    /**
     * @param data 要发送的数据
     * @param len 数据长度
     * @param time_out 超时时间, 轮询模式在 MSPM0 上没有真正的超时控制, 该参数仅保留接口
     * @return 0 成功, 非 0 失败/忙
     */
    uint8_t Transmit(const uint8_t *data, uint16_t len, uint32_t time_out = 1) const;

    /**
     * @brief 先拷贝到内部 tx_buf_ 再发送, 适合异步发送场景
     * @note  若上一次发送尚未完成则返回 kBusy, 本次数据直接丢弃
     */
    uint8_t TransmitAdd(const uint8_t *data, uint16_t len);

    uint8_t Receive(uint8_t *data, uint16_t len, uint32_t time_out);
    uint8_t StartReceive();
    uint8_t StopReceive();

    /**
     * @brief 中断分发入口, 由 UARTx_IRQHandler 调用
     * @warning 外部禁止调用, ISR 已通过 drv_it_bridge.h 接入
     */
    static void HandleInterrupt(UART_Regs *huart);

protected:
    //
    UART_Regs *huart_;
    uint8_t rx_buf_[UART_RX_BUF_SIZE] = {};

    // TransmitAdd 的独立发送缓冲, 与 rx_buf_ 分开避免发送中被接收覆盖
    static constexpr uint16_t kTxBufSize = 256;
    uint8_t tx_buf_[kTxBufSize] = {};

    Mode tx_mode_ = Mode::Polling;
    Mode rx_mode_ = Mode::Polling;

    RxCallback rx_callback_ = nullptr;
    uint16_t rx_bytes_ = 0;
    uint16_t rx_index_ = 0;

    uint8_t tx_dma_ch_ = kNoChannel;
    uint8_t rx_dma_ch_ = kNoChannel;

    // 中断/DMA 发送状态; Transmit 是 const, 因此用 mutable
    mutable bool tx_busy_ = false;
    mutable const uint8_t *tx_src_ = nullptr;
    mutable uint16_t tx_len_ = 0;
    mutable uint16_t tx_index_ = 0;

    void OnInterrupt(DL_UART_IIDX iidx);
    void OnRxIrq();
    void OnRxTimeoutIrq();
    void OnTxIrq() const;
    void OnTxDmaDone() const;
    void OnRxDmaDone();

    // 中断发送: 在 TX FIFO 有空位时续填, 填完关闭 TX 中断
    void FillTxFifo() const;

    uint8_t StartDmaTx(const uint8_t *data, uint16_t len) const;
    uint8_t StartDmaRx();
    uint16_t GetDmaRxCount() const;

    static uint32_t ChannelMask(uint8_t channel)
    {
        return DL_DMA_INTERRUPT_CHANNEL0 << channel;
    }

private:
    //
    static constexpr uint8_t kMaxInstances = 3;
    static Uart *instances_[kMaxInstances];

    static void RegisterInstance(UART_Regs *huart, Uart *self);
    static Uart *FindInstance(UART_Regs *huart);
};

} // namespace drv

#endif // DRV_UART_H
