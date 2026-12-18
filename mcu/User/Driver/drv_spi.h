/**
 * @file drv_spi.h
 * @author lyh
 * @date 2026-11-20
 * @brief SPI 驱动: 阻塞 + DMA 双模式, 软件片选由驱动代管, 接口与 STM32 版一致
 *
 * MSPM0 侧的类型替换:
 *   SPI_HandleTypeDef*   ->  SPI_Regs*(如 SPI_IMU_INST)
 *   GPIO_TypeDef*        ->  GPIO_Regs*
 *   GPIO_PinState        ->  bool(true = 高电平)
 *
 * 注意:
 *   - 若 SPI 外设用的是硬件片选(SysConfig 里的 CS0), 构造时 cs_port 传 nullptr,
 *     驱动不会碰片选, 由外设自己拉 NSS。
 *   - DMA 通道由 SysConfig 固定分配, 使用 DMA 接口前必须调用 SetDmaChannels()。
 */
#ifndef DRV_SPI_H
#define DRV_SPI_H

#include "ti_msp_dl_config.h"

namespace drv
{

class Spi
{
public:
    // 阻塞接口的默认超时时间(ms)
    static constexpr uint32_t kDefaultTimeoutMs = 100;

    // 未配置的 DMA 通道
    static constexpr uint8_t kNoChannel = 0xFF;

    // 未指定片选引脚
    static constexpr uint32_t kNoPin = 0;

    // 本驱动所有 API 的调用结果
    enum class Status
    {
        Ok = 0,     // 调用成功
        Busy,       // 外设或 DMA 正忙
        Error,      // 调用失败(参数非法 / 传输错误 / 超时)
    };

    //
    // DMA 传输完成回调, 在中断上下文调用。
    // 发送、接收、全双工三种 DMA 接口共用这一个回调。
    using CompleteCallback = void (*)(Status status);

    /**
     * @brief 构造: 绑定 SPI 外设与片选引脚
     * @param hspi CubeMX/SysConfig 初始化的 SPI 外设
     * @param cs_port 片选所在端口, 传 nullptr 表示本驱动不管理片选(硬件片选)
     * @param cs_pin 片选引脚掩码
     * @param cs_active 片选有效电平, 默认低电平有效
     */
    explicit Spi(SPI_Regs *hspi,
                 GPIO_Regs *cs_port,
                 uint32_t cs_pin,
                 bool cs_active = false)
        : hspi_(hspi), cs_port_(cs_port), cs_pin_(cs_pin), cs_active_(cs_active)
    {
        RegisterInstance(hspi, this);
    }

    // 一个 SPI 外设对应一个驱动对象, 不能拷贝
    Spi() = delete;
    Spi(const Spi &) = delete;
    Spi &operator=(const Spi &) = delete;

    /**
     * @brief 指定 DMA 通道(由 SysConfig 分配)
     */
    void SetDmaChannels(uint8_t tx_ch, uint8_t rx_ch)
    {
        tx_dma_ch_ = tx_ch;
        rx_dma_ch_ = rx_ch;
    }

    /**
     * @brief 软件侧初始化: 片选回空闲、清内部标志
     * @note 硬件初始化由 SysConfig 完成, 本函数不碰 SPI 寄存器
     */
    void Init();

    /**
     * @brief 自动片选开关, 默认开启
     * @param enable false 时传输函数不碰片选, 由调用者自己 Select()/Deselect()
     */
    void EnableAutoCs(bool enable) { auto_cs_ = enable; }

    // 片选有效 / 空闲; cs_port 为 nullptr 时是空操作
    void Select();
    void Deselect();

    /**
     * @brief 阻塞发送
     */
    Status Transmit(const uint8_t *data, uint16_t len, uint32_t timeout = kDefaultTimeoutMs);

    /**
     * @brief 阻塞接收
     * @note MSPM0 主机模式下接收时钟由发送产生, 内部会发送 0xFF 填充字节
     */
    Status Receive(uint8_t *data, uint16_t len, uint32_t timeout = kDefaultTimeoutMs);

    /**
     * @brief 阻塞全双工收发
     */
    Status TransmitReceive(const uint8_t *tx, uint8_t *rx, uint16_t len,
                           uint32_t timeout = kDefaultTimeoutMs);

    /**
     * @brief DMA 发送, 立即返回
     * @param data 发送缓冲, DMA 结束前不能释放或改写
     */
    Status TransmitDma(const uint8_t *data, uint16_t len);

    /**
     * @brief DMA 接收, 立即返回
     * @param data 接收缓冲, DMA 结束前不能释放
     */
    Status ReceiveDma(uint8_t *data, uint16_t len);

    /**
     * @brief DMA 全双工收发, 立即返回
     */
    Status TransmitReceiveDma(const uint8_t *tx, uint8_t *rx, uint16_t len);

    // 外设是否正在传输(DMA 未结束或硬件仍忙)
    bool IsBusy() const;

    // 注册 DMA 完成回调, 允许为 nullptr
    void RegisterCompleteCallback(CompleteCallback cb) { complete_callback_ = cb; }

    /**
     * @brief DMA 通道完成后的分发入口, 由 SPIx_IRQHandler 调用
     * @warning 外部禁止调用, ISR 已通过 drv_it_bridge.h 接入
     */
    static void HandleDmaComplete(uint8_t channel);

    /**
     * @brief TX FIFO 空事件, 用于软件片选时确认总线空闲后再释放
     * @warning 外部禁止调用, ISR 已通过 drv_it_bridge.h 接入
     */
    static void HandleTxEmpty(SPI_Regs *hspi);

protected:
    //
    SPI_Regs *hspi_;

    GPIO_Regs *cs_port_ = nullptr;
    uint32_t cs_pin_ = kNoPin;
    bool cs_active_ = false;    // true 表示高电平有效

    bool auto_cs_ = true;       // 传输函数是否自动操作片选
    bool cs_held_ = false;      // 当前是否由本驱动持有片选
    bool cs_by_dma_ = false;    // 片选是否是本次 DMA 启动时自动拉的
    volatile bool dma_busy_ = false;

    // 软件片选时,DMA 传输完成但硬件仍忙 -> 延后释放片选并回调
    bool cs_release_pending_ = false;
    Status pending_status_ = Status::Ok;

    uint8_t tx_dma_ch_ = kNoChannel;
    uint8_t rx_dma_ch_ = kNoChannel;

    // 本次 DMA 还等哪些通道完成(位掩码 = 1 << 通道号)
    volatile uint32_t dma_pending_mask_ = 0;

    CompleteCallback complete_callback_ = nullptr;

    // 需要自动片选时拉低并返回 true; 已经持有片选或关闭了自动片选则返回 false
    bool AutoSelect();
    void AutoDeselect(bool selected);

    // DMA 结束后的统一收尾: 清忙标志 -> 释放片选 -> 执行回调
    void OnDmaComplete(Status status);
    void ReleaseCsAndNotify();

    Status StartDma(const uint8_t *tx, uint8_t *rx, uint16_t len);

    // 阻塞收发的基本单元, 带超时
    bool WaitTxReady(uint32_t deadline_ms);
    bool WaitRxReady(uint32_t deadline_ms);
    bool WaitIdle(uint32_t deadline_ms);
    void DrainRx();

private:
    //
    static constexpr uint8_t kMaxInstances = 2;
    static Spi *instances_[kMaxInstances];

    static void RegisterInstance(SPI_Regs *hspi, Spi *self);
    static Spi *FindInstance(SPI_Regs *hspi);
    static Spi *FindByChannel(uint8_t channel);
};

} // namespace drv

#endif // DRV_SPI_H
