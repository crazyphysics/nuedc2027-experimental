/**
 * @file drv_spi.cpp
 * @author lyh
 * @date 2026-11-20
 * @brief SPI 驱动: 阻塞 + DMA 双模式, 软件片选由驱动代管
 */
#include "drv_spi.h"

#include "drv_systick.h"

namespace drv
{

namespace
{

// ReceiveDma 需要发送占位字节来产生时钟
constexpr uint16_t kDummyTxSize = 256;
uint8_t dummy_tx[kDummyTxSize] = {};

inline uint32_t ChannelMask(uint8_t channel)
{
    return DL_DMA_INTERRUPT_CHANNEL0 << channel;
}

} // namespace

// 实例表：构造时注册，供 DMA 完成回调按外设/通道反查对象
Spi *Spi::instances_[kMaxInstances] = {};

// 找一个空槽登记自己；槽位数量由 kMaxInstances 决定，注册过或超出则静默丢弃
void Spi::RegisterInstance(SPI_Regs *hspi, Spi *self)
{
    for (auto &slot : instances_)
    {
        if (slot == nullptr)
        {
            slot = self;
            return;
        }
        if (slot->hspi_ == hspi)
        {
            return;
        }
    }
}

Spi *Spi::FindInstance(SPI_Regs *hspi)
{
    for (auto *inst : instances_)
    {
        if (inst != nullptr && inst->hspi_ == hspi)
        {
            return inst;
        }
    }
    return nullptr;
}

Spi *Spi::FindByChannel(uint8_t channel)
{
    for (auto *inst : instances_)
    {
        if (inst != nullptr &&
            (inst->tx_dma_ch_ == channel || inst->rx_dma_ch_ == channel))
        {
            return inst;
        }
    }
    return nullptr;
}

/**
 * @brief 软件侧初始化: 片选回空闲、清内部标志
 */
void Spi::Init()
{
    dma_busy_ = false;
    cs_by_dma_ = false;
    cs_release_pending_ = false;
    dma_pending_mask_ = 0;
    Deselect();
}

void Spi::Select()
{
    if (cs_port_ == nullptr || cs_pin_ == kNoPin)
    {
        return;
    }

    cs_held_ = true;
    if (cs_active_)
    {
        DL_GPIO_setPins(cs_port_, cs_pin_);
    }
    else
    {
        DL_GPIO_clearPins(cs_port_, cs_pin_);
    }
}

void Spi::Deselect()
{
    if (cs_port_ == nullptr || cs_pin_ == kNoPin)
    {
        return;
    }

    cs_held_ = false;
    if (cs_active_)
    {
        DL_GPIO_clearPins(cs_port_, cs_pin_);
    }
    else
    {
        DL_GPIO_setPins(cs_port_, cs_pin_);
    }
}

// 需要自动片选时拉选并返回 true; 已经持有片选或关闭了自动片选则返回 false
bool Spi::AutoSelect()
{
    if (!auto_cs_ || cs_held_ || cs_port_ == nullptr)
    {
        return false;
    }

    Select();
    return true;
}

// 只释放本次由 AutoSelect() 拉起的片选
void Spi::AutoDeselect(bool selected)
{
    if (selected)
    {
        Deselect();
    }
}

bool Spi::WaitTxReady(uint32_t timeout_ms)
{
    const uint32_t start = static_cast<uint32_t>(SysTick_GetCurrentTimeMs());
    while (DL_SPI_isTXFIFOFull(hspi_))
    {
        if (static_cast<uint32_t>(SysTick_GetCurrentTimeMs()) - start >= timeout_ms)
        {
            return false;
        }
    }
    return true;
}

bool Spi::WaitRxReady(uint32_t timeout_ms)
{
    const uint32_t start = static_cast<uint32_t>(SysTick_GetCurrentTimeMs());
    while (DL_SPI_isRXFIFOEmpty(hspi_))
    {
        if (static_cast<uint32_t>(SysTick_GetCurrentTimeMs()) - start >= timeout_ms)
        {
            return false;
        }
    }
    return true;
}

bool Spi::WaitIdle(uint32_t timeout_ms)
{
    const uint32_t start = static_cast<uint32_t>(SysTick_GetCurrentTimeMs());
    while (DL_SPI_isBusy(hspi_))
    {
        if (static_cast<uint32_t>(SysTick_GetCurrentTimeMs()) - start >= timeout_ms)
        {
            return false;
        }
    }
    return true;
}

void Spi::DrainRx()
{
    while (!DL_SPI_isRXFIFOEmpty(hspi_))
    {
        (void)DL_SPI_receiveData8(hspi_);
    }
}

/**
 * @brief 阻塞发送
 */
Spi::Status Spi::Transmit(const uint8_t *data, uint16_t len, uint32_t timeout)
{
    if (data == nullptr || len == 0)
    {
        return Status::Error;
    }

    const bool selected = AutoSelect();
    Status result = Status::Ok;

    for (uint16_t i = 0; i < len; ++i)
    {
        if (!WaitTxReady(timeout))
        {
            result = Status::Error;
            break;
        }
        DL_SPI_transmitData8(hspi_, data[i]);
        // 同时产生的接收字节没有意义, 及时清掉避免 RX FIFO 满
        DrainRx();
    }

    if (result == Status::Ok && !WaitIdle(timeout))
    {
        result = Status::Error;
    }
    DrainRx();

    AutoDeselect(selected);
    return result;
}

/**
 * @brief 阻塞接收: 主机模式下靠发送占位字节产生时钟
 */
Spi::Status Spi::Receive(uint8_t *data, uint16_t len, uint32_t timeout)
{
    if (data == nullptr || len == 0)
    {
        return Status::Error;
    }

    const bool selected = AutoSelect();
    Status result = Status::Ok;

    // 先发第一个占位字节, 之后每读一个字节前先把下一个写进去,
    // 让 TX FIFO 始终非空, 硬件片选不会在字节之间被释放
    if (!WaitTxReady(timeout))
    {
        AutoDeselect(selected);
        return Status::Error;
    }
    DL_SPI_transmitData8(hspi_, 0xFF);

    for (uint16_t i = 0; i < len; ++i)
    {
        if (i + 1 < len)
        {
            if (!WaitTxReady(timeout))
            {
                result = Status::Error;
                break;
            }
            DL_SPI_transmitData8(hspi_, 0xFF);
        }

        if (!WaitRxReady(timeout))
        {
            result = Status::Error;
            break;
        }
        data[i] = DL_SPI_receiveData8(hspi_);
    }

    if (result == Status::Ok && !WaitIdle(timeout))
    {
        result = Status::Error;
    }

    AutoDeselect(selected);
    return result;
}

/**
 * @brief 阻塞全双工收发
 */
Spi::Status Spi::TransmitReceive(const uint8_t *tx, uint8_t *rx, uint16_t len,
                                 uint32_t timeout)
{
    if (tx == nullptr || rx == nullptr || len == 0)
    {
        return Status::Error;
    }

    const bool selected = AutoSelect();
    Status result = Status::Ok;

    // 先把 tx[0] 写进 FIFO, 之后每读一个字节前先写下一个,
    // 保证 TX FIFO 始终非空, 硬件片选不会在字节之间被释放
    if (!WaitTxReady(timeout))
    {
        AutoDeselect(selected);
        return Status::Error;
    }
    DL_SPI_transmitData8(hspi_, tx[0]);

    for (uint16_t i = 0; i < len; ++i)
    {
        if (i + 1 < len)
        {
            if (!WaitTxReady(timeout))
            {
                result = Status::Error;
                break;
            }
            DL_SPI_transmitData8(hspi_, tx[i + 1]);
        }

        if (!WaitRxReady(timeout))
        {
            result = Status::Error;
            break;
        }
        rx[i] = DL_SPI_receiveData8(hspi_);
    }

    if (result == Status::Ok && !WaitIdle(timeout))
    {
        result = Status::Error;
    }

    AutoDeselect(selected);
    return result;
}

/**
 * @brief DMA 公共启动流程: rx 先挂、tx 后挂
 */
Spi::Status Spi::StartDma(const uint8_t *tx, uint8_t *rx, uint16_t len)
{
    if (len == 0 || (tx == nullptr && rx == nullptr))
    {
        return Status::Error;
    }
    if (dma_busy_)
    {
        return Status::Busy;
    }
    if (tx != nullptr && tx_dma_ch_ == kNoChannel)
    {
        return Status::Error;
    }
    if (rx != nullptr && rx_dma_ch_ == kNoChannel)
    {
        return Status::Error;
    }

    const bool selected = AutoSelect();
    cs_by_dma_ = selected;
    cs_release_pending_ = false;
    dma_pending_mask_ = 0;

    DL_SPI_enableDMATransmitEvent(hspi_);
    DL_SPI_enableDMAReceiveEvent(hspi_, DL_SPI_DMA_INTERRUPT_RX);

    if (rx != nullptr)
    {
        DL_DMA_disableChannel(DMA, rx_dma_ch_);
        DL_DMA_setSrcAddr(DMA, rx_dma_ch_, reinterpret_cast<uint32_t>(&hspi_->RXDATA));
        DL_DMA_setDestAddr(DMA, rx_dma_ch_, reinterpret_cast<uint32_t>(rx));
        DL_DMA_setTransferSize(DMA, rx_dma_ch_, len);
        DL_DMA_clearInterruptStatus(DMA, ChannelMask(rx_dma_ch_));
        DL_DMA_disableInterrupt(DMA, ChannelMask(rx_dma_ch_));
        dma_pending_mask_ |= (1u << rx_dma_ch_);
        DL_DMA_enableChannel(DMA, rx_dma_ch_);
    }

    if (tx != nullptr)
    {
        DL_DMA_disableChannel(DMA, tx_dma_ch_);
        DL_DMA_setSrcAddr(DMA, tx_dma_ch_, reinterpret_cast<uint32_t>(tx));
        DL_DMA_setDestAddr(DMA, tx_dma_ch_, reinterpret_cast<uint32_t>(&hspi_->TXDATA));
        DL_DMA_setTransferSize(DMA, tx_dma_ch_, len);
        DL_DMA_clearInterruptStatus(DMA, ChannelMask(tx_dma_ch_));
        DL_DMA_disableInterrupt(DMA, ChannelMask(tx_dma_ch_));
        dma_pending_mask_ |= (1u << tx_dma_ch_);
        DL_DMA_enableChannel(DMA, tx_dma_ch_);
    }

    dma_busy_ = true;
    return Status::Ok;
}

/**
 * @brief DMA 发送
 * @note  RX FIFO 中同时收到的字节在完成后丢弃
 */
Spi::Status Spi::TransmitDma(const uint8_t *data, uint16_t len)
{
    return StartDma(data, nullptr, len);
}

/**
 * @brief DMA 接收: 内部用占位缓冲产生时钟, 长度不能超过 kDummyTxSize
 */
Spi::Status Spi::ReceiveDma(uint8_t *data, uint16_t len)
{
    if (data == nullptr || len == 0 || len > kDummyTxSize)
    {
        return Status::Error;
    }
    return StartDma(dummy_tx, data, len);
}

/**
 * @brief DMA 全双工收发
 */
Spi::Status Spi::TransmitReceiveDma(const uint8_t *tx, uint8_t *rx, uint16_t len)
{
    return StartDma(tx, rx, len);
}

bool Spi::IsBusy() const
{
    return dma_busy_ || DL_SPI_isBusy(hspi_);
}

/**
 * @brief DMA 结束后: 清忙标志 -> 释放片选 -> 执行回调
 */
void Spi::OnDmaComplete(Status status)
{
    dma_busy_ = false;
    pending_status_ = status;

    // 软件片选时, DMA 完成不代表最后一个字节已经移出, 等 TX_EMPTY 再释放
    if (cs_by_dma_ && DL_SPI_isBusy(hspi_))
    {
        cs_release_pending_ = true;
        return;
    }

    ReleaseCsAndNotify();
}

void Spi::ReleaseCsAndNotify()
{
    // 发送期间积攒的接收字节没有意义
    DrainRx();

    if (cs_by_dma_)
    {
        cs_by_dma_ = false;
        Deselect();
    }

    if (complete_callback_ != nullptr)
    {
        complete_callback_(pending_status_);
    }
}

// DMA 通道完成的分发入口: 按通道号反查实例
void Spi::HandleDmaComplete(uint8_t channel)
{
    Spi *self = FindByChannel(channel);
    if (self == nullptr || !self->dma_busy_)
    {
        return;
    }

    const uint32_t bit = 1u << channel;
    if ((self->dma_pending_mask_ & bit) == 0)
    {
        return;
    }

    self->dma_pending_mask_ &= ~bit;
    if (self->dma_pending_mask_ == 0)
    {
        self->OnDmaComplete(Status::Ok);
    }
}

// TX FIFO 空: 软件片选延后释放在这里完成
void Spi::HandleTxEmpty(SPI_Regs *hspi)
{
    Spi *self = FindInstance(hspi);
    if (self == nullptr)
    {
        return;
    }

    if (self->cs_release_pending_ && !DL_SPI_isBusy(hspi))
    {
        self->cs_release_pending_ = false;
        self->ReleaseCsAndNotify();
    }
}

} // namespace drv
