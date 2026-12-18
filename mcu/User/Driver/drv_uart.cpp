/**
 * @file drv_uart.cpp
 * @author lyh
 * @date 2026-11-20
 * @brief UART 驱动实现
 */
#include "drv_uart.h"

#include <cstring>

namespace drv
{

// 实例表：构造时注册，供中断回调按外设反查对象
Uart *Uart::instances_[kMaxInstances] = {};

void Uart::Init(Mode tx_mode, Mode rx_mode)
{
    tx_mode_ = tx_mode;
    rx_mode_ = rx_mode;

    // SysConfig 默认打开了 RX / RX 超时中断。轮询模式必须关掉,
    // 否则收到的字节会被 ISR 抢走, Receive() 永远读不到。
    if (rx_mode_ == Mode::Polling)
    {
        DL_UART_disableInterrupt(huart_,
                                 DL_UART_INTERRUPT_RX | DL_UART_INTERRUPT_RX_TIMEOUT_ERROR);
    }
}

void Uart::SetRxModePolling()
{
    // 先按当前模式停止接收(DMA 关通道 / 中断关使能), 再切到轮询
    StopReceive();
    rx_mode_ = Mode::Polling;
}

// 找一个空槽登记自己；槽位数量由 kMaxInstances 决定，注册过或超出则静默丢弃
void Uart::RegisterInstance(UART_Regs *huart, Uart *self)
{
    for (auto &slot : instances_)
    {
        if (slot == nullptr)
        {
            slot = self;
            return;
        }
        // 同一个 UART 外设只登记一次
        if (slot->huart_ == huart)
        {
            return;
        }
    }
}

Uart *Uart::FindInstance(UART_Regs *huart)
{
    for (auto *inst : instances_)
    {
        if (inst != nullptr && inst->huart_ == huart)
        {
            return inst;
        }
    }
    return nullptr;
}

uint8_t Uart::SetRxModeDma()
{
    rx_mode_ = Mode::DMA;
    return StartReceive();
}

uint8_t Uart::SetRxModeInterrupt(uint16_t bytes)
{
    if (bytes == 0)
    {
        return kError;
    }
    if (bytes > UART_RX_BUF_SIZE)
    {
        bytes = UART_RX_BUF_SIZE;
    }

    rx_mode_ = Mode::Interrupt;
    rx_bytes_ = bytes;
    rx_index_ = 0;
    return StartReceive();
}

/**
 * @brief 发送数据
 * @note 轮询模式会阻塞到发完; 中断/DMA 模式立即返回, 调用方缓冲需保持有效
 */
uint8_t Uart::Transmit(const uint8_t *data, uint16_t len, uint32_t time_out) const
{
    (void)time_out;

    if (data == nullptr || len == 0)
    {
        return kError;
    }

    switch (tx_mode_)
    {
    case Mode::Polling:
        for (uint16_t i = 0; i < len; ++i)
        {
            DL_UART_transmitDataBlocking(huart_, data[i]);
        }
        return kOk;

    case Mode::Interrupt:
        if (tx_busy_)
        {
            return kBusy;
        }
        tx_src_ = data;
        tx_len_ = len;
        tx_index_ = 0;
        tx_busy_ = true;
        DL_UART_enableInterrupt(huart_, DL_UART_INTERRUPT_TX);
        FillTxFifo();
        return kOk;

    case Mode::DMA:
        if (tx_dma_ch_ == kNoChannel)
        {
            return kError;
        }
        return StartDmaTx(data, len);

    default:
        return kError;
    }
}

/**
 * @brief 先拷贝到内部 tx_buf_ 再发送
 */
uint8_t Uart::TransmitAdd(const uint8_t *data, uint16_t len)
{
    if (tx_busy_)
    {
        return kBusy;
    }
    if (data == nullptr || len == 0)
    {
        return kError;
    }

    if (len > sizeof(tx_buf_))
    {
        len = sizeof(tx_buf_);
    }
    memcpy(tx_buf_, data, len);
    return Transmit(tx_buf_, len);
}

uint8_t Uart::Receive(uint8_t *data, uint16_t len, uint32_t time_out)
{
    (void)time_out;

    if (data == nullptr || len == 0)
    {
        return kError;
    }

    for (uint16_t i = 0; i < len; ++i)
    {
        data[i] = DL_UART_receiveDataBlocking(huart_);
    }
    return kOk;
}

/**
 * @brief 开启接收
 */
uint8_t Uart::StartReceive()
{
    if (rx_mode_ == Mode::Interrupt)
    {
        rx_index_ = 0;
        DL_UART_enableInterrupt(huart_,
                                DL_UART_INTERRUPT_RX | DL_UART_INTERRUPT_RX_TIMEOUT_ERROR);
        return kOk;
    }

    if (rx_mode_ == Mode::DMA)
    {
        return StartDmaRx();
    }

    // 轮询模式不需要"开启接收"
    return kError;
}

uint8_t Uart::StopReceive()
{
    if (rx_mode_ == Mode::DMA)
    {
        if (rx_dma_ch_ != kNoChannel)
        {
            DL_DMA_disableChannel(DMA, rx_dma_ch_);
        }
        return kOk;
    }

    DL_UART_disableInterrupt(huart_, DL_UART_INTERRUPT_RX | DL_UART_INTERRUPT_RX_TIMEOUT_ERROR);
    return kOk;
}

/**
 * @brief 配置 DMA 发送: 调用方缓冲 -> UART TXDATA
 * @note  UART1 的 DMA TX 事件由 SysConfig 打开, 其他 UART 需在 syscfg 里补 DMA 通道
 */
uint8_t Uart::StartDmaTx(const uint8_t *data, uint16_t len) const
{
    if (tx_dma_ch_ == kNoChannel)
    {
        return kError;
    }
    if (tx_busy_)
    {
        return kBusy;
    }

    DL_DMA_disableChannel(DMA, tx_dma_ch_);
    // 显式指定地址方向: 源缓冲递增, UART TXDATA 固定; 不依赖 SysConfig 生成值
    DL_DMA_setSrcIncrement(DMA, tx_dma_ch_, DL_DMA_ADDR_INCREMENT);
    DL_DMA_setDestIncrement(DMA, tx_dma_ch_, DL_DMA_ADDR_UNCHANGED);
    DL_DMA_setSrcAddr(DMA, tx_dma_ch_, reinterpret_cast<uint32_t>(data));
    DL_DMA_setDestAddr(DMA, tx_dma_ch_, reinterpret_cast<uint32_t>(&huart_->TXDATA));
    DL_DMA_setTransferSize(DMA, tx_dma_ch_, len);
    DL_DMA_clearInterruptStatus(DMA, ChannelMask(tx_dma_ch_));
    DL_DMA_disableInterrupt(DMA, ChannelMask(tx_dma_ch_));

    DL_UART_enableDMATransmitEvent(huart_);
    DL_DMA_enableChannel(DMA, tx_dma_ch_);

    tx_busy_ = true;
    return kOk;
}

/**
 * @brief 配置 DMA 接收: UART RXDATA -> rx_buf_, 长度固定 UART_RX_BUF_SIZE
 * @note  数据由 PollDmaRx() 轮询取走; DMA 会把 FIFO 搬空, 不能依赖 RX 超时中断定帧
 */
uint8_t Uart::StartDmaRx()
{
    if (rx_dma_ch_ == kNoChannel)
    {
        return kError;
    }

    DL_DMA_disableChannel(DMA, rx_dma_ch_);
    // 显式指定地址方向: UART RXDATA 固定, 接收缓冲递增
    DL_DMA_setSrcIncrement(DMA, rx_dma_ch_, DL_DMA_ADDR_UNCHANGED);
    DL_DMA_setDestIncrement(DMA, rx_dma_ch_, DL_DMA_ADDR_INCREMENT);
    DL_DMA_setSrcAddr(DMA, rx_dma_ch_, reinterpret_cast<uint32_t>(&huart_->RXDATA));
    DL_DMA_setDestAddr(DMA, rx_dma_ch_, reinterpret_cast<uint32_t>(rx_buf_));
    DL_DMA_setTransferSize(DMA, rx_dma_ch_, UART_RX_BUF_SIZE);
    DL_DMA_clearInterruptStatus(DMA, ChannelMask(rx_dma_ch_));
    // 关掉通道自身的 DMA 中断, 避免逐字节进中断
    DL_DMA_disableInterrupt(DMA, ChannelMask(rx_dma_ch_));

    DL_UART_enableDMAReceiveEvent(huart_, DL_UART_DMA_INTERRUPT_RX);
    // DMA 会立即把 RX FIFO 搬空, RX 超时中断不会产生, 接收改由 PollDmaRx() 轮询
    DL_UART_disableInterrupt(huart_,
                             DL_UART_INTERRUPT_RX | DL_UART_INTERRUPT_RX_TIMEOUT_ERROR);
    DL_DMA_enableChannel(DMA, rx_dma_ch_);

    rx_index_ = 0;
    return kOk;
}

void Uart::PollDmaRx()
{
    if (rx_mode_ != Mode::DMA || rx_dma_ch_ == kNoChannel)
    {
        return;
    }

    if (GetDmaRxCount() == 0 && DL_UART_isRXFIFOEmpty(huart_))
    {
        return;
    }

    // 先停 DMA 再取数, 避免回调期间 DMA 继续往缓冲写
    DL_DMA_disableChannel(DMA, rx_dma_ch_);
    uint16_t len = GetDmaRxCount();

    // 少量留在 FIFO 里的字节一并收走
    while (!DL_UART_isRXFIFOEmpty(huart_) && len < UART_RX_BUF_SIZE)
    {
        rx_buf_[len++] = DL_UART_receiveData(huart_);
    }

    if (len > 0 && rx_callback_ != nullptr)
    {
        rx_callback_(rx_buf_, len);
    }

    StartDmaRx();
}

/**
 * @brief 本次 DMA 接收已经搬了多少字节
 * @note  目的地址随每次搬运递增; 地址回绕时按整缓冲处理
 */
uint16_t Uart::GetDmaRxCount() const
{
    if (rx_dma_ch_ == kNoChannel)
    {
        return 0;
    }

    const uint32_t base = reinterpret_cast<uint32_t>(rx_buf_);
    const uint32_t dest = DL_DMA_getDestAddr(DMA, rx_dma_ch_);

    if (dest >= base && (dest - base) <= UART_RX_BUF_SIZE)
    {
        return static_cast<uint16_t>(dest - base);
    }
    return UART_RX_BUF_SIZE;
}

/**
 * @brief 中断发送: FIFO 有空位就续填
 */
void Uart::FillTxFifo() const
{
    while (tx_index_ < tx_len_ && !DL_UART_isTXFIFOFull(huart_))
    {
        DL_UART_transmitData(huart_, tx_src_[tx_index_]);
        tx_index_++;
    }

    if (tx_index_ >= tx_len_)
    {
        DL_UART_disableInterrupt(huart_, DL_UART_INTERRUPT_TX);
        tx_busy_ = false;
    }
}

/**
 * @brief 一次中断里把挂起的中断全部处理完
 *
 * 处理完后, 生成代码里原有的 switch(DL_UART_Main_getPendingInterrupt(...))
 * 只会读到 NO_INTERRUPT, 落到 default, 不会重复处理。
 */
void Uart::HandleInterrupt(UART_Regs *huart)
{
    Uart *self = FindInstance(huart);
    if (self == nullptr)
    {
        return;
    }

    // 防止某个源无法通过读 IIDX 清除时死循环
    for (uint8_t guard = 0; guard < 16; ++guard)
    {
        const DL_UART_IIDX iidx = DL_UART_getPendingInterrupt(huart);
        if (iidx == DL_UART_IIDX_NO_INTERRUPT)
        {
            break;
        }
        self->OnInterrupt(iidx);
    }
}

void Uart::OnInterrupt(DL_UART_IIDX iidx)
{
    switch (iidx)
    {
    case DL_UART_IIDX_RX:
        OnRxIrq();
        break;

    case DL_UART_IIDX_RX_TIMEOUT_ERROR:
        OnRxTimeoutIrq();
        break;

    case DL_UART_IIDX_TX:
        OnTxIrq();
        break;

    case DL_UART_IIDX_DMA_DONE_RX:
        OnRxDmaDone();
        break;

    case DL_UART_IIDX_DMA_DONE_TX:
        OnTxDmaDone();
        break;

    default:
        break;
    }
}

/**
 * @brief RX FIFO 有数据: 中断模式按固定长度收满后回调
 */
void Uart::OnRxIrq()
{
    if (rx_mode_ != Mode::Interrupt)
    {
        // 没开中断接收时也要把 FIFO 读空, 否则 RX 中断会一直挂起
        while (!DL_UART_isRXFIFOEmpty(huart_))
        {
            (void)DL_UART_receiveData(huart_);
        }
        return;
    }

    if (rx_bytes_ == 0)
    {
        // 未指定长度: 只清 FIFO, 不回调
        while (!DL_UART_isRXFIFOEmpty(huart_))
        {
            (void)DL_UART_receiveData(huart_);
        }
        return;
    }

    // 一次中断把 FIFO 排空: 不能只取一组就等下一次中断,
    // 否则中断源被清除后, 剩余字节可能一直留在 FIFO 里
    while (!DL_UART_isRXFIFOEmpty(huart_))
    {
        while (!DL_UART_isRXFIFOEmpty(huart_) && rx_index_ < rx_bytes_)
        {
            rx_buf_[rx_index_++] = DL_UART_receiveData(huart_);
        }

        if (rx_index_ >= rx_bytes_)
        {
            const uint16_t len = rx_bytes_;
            rx_index_ = 0;
            if (rx_callback_ != nullptr)
            {
                rx_callback_(rx_buf_, len);
            }
        }
    }
}

/**
 * @brief 总线空闲超时 = 一帧结束
 * - DMA 模式: 按 DMA 目标地址算出本帧长度, 回调后重新挂起
 * - 中断模式: 只把 FIFO 里残余数据收进缓冲
 */
void Uart::OnRxTimeoutIrq()
{
    if (rx_mode_ == Mode::Interrupt)
    {
        OnRxIrq();
        return;
    }

    if (rx_mode_ != Mode::DMA)
    {
        // 轮询模式: 读空 FIFO 才能清掉 RX 超时标志
        while (!DL_UART_isRXFIFOEmpty(huart_))
        {
            (void)DL_UART_receiveData(huart_);
        }
        return;
    }

    uint16_t len = GetDmaRxCount();

    // DMA 可能还有几个字节停在 FIFO 里, 一并收进来
    while (!DL_UART_isRXFIFOEmpty(huart_) && len < UART_RX_BUF_SIZE)
    {
        rx_buf_[len++] = DL_UART_receiveData(huart_);
    }

    if (rx_callback_ != nullptr)
    {
        rx_callback_(rx_buf_, len);
    }

    // 回调结束后再重装, 避免回调期间被新数据覆盖
    StartDmaRx();
}

/**
 * @brief DMA 收满整个缓冲(安全网): 按整帧回调后重新挂起
 */
void Uart::OnRxDmaDone()
{
    if (rx_mode_ != Mode::DMA)
    {
        return;
    }

    uint16_t len = GetDmaRxCount();
    if (len == 0)
    {
        len = UART_RX_BUF_SIZE;
    }

    if (rx_callback_ != nullptr)
    {
        rx_callback_(rx_buf_, len);
    }

    StartDmaRx();
}

void Uart::OnTxIrq() const
{
    FillTxFifo();
}

void Uart::OnTxDmaDone() const
{
    if (tx_dma_ch_ != kNoChannel)
    {
        DL_DMA_disableChannel(DMA, tx_dma_ch_);
    }
    tx_busy_ = false;
}

} // namespace drv
