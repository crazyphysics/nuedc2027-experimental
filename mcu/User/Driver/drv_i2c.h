/**
 * @file    drv_i2c.h
 * @author  lyh
 * @date    2026-12-19
 * @brief   I2C 控制器驱动: 阻塞轮询方式, 无中断、无 DMA
 */
#ifndef DRV_I2C_H
#define DRV_I2C_H

#include <cstdint>

#include "ti_msp_dl_config.h"

namespace drv
{

class I2c
{
public:
    enum class Status : uint8_t
    {
        kOk = 0,   // 传输成功
        kError,    // NACK / 仲裁丢失 / 总线错误
        kTimeout,  // 等待总线空闲或传输完成超时
    };

    explicit I2c(I2C_Regs *i2c);

    I2c() = delete;
    I2c(const I2c &) = delete;

    // 关闭外设中断并清空 FIFO; SysConfig 初始化完成后调用一次
    void Init();

    // 写数据到 7 位地址设备
    Status Write(uint8_t address, const uint8_t *data, uint16_t length);

    // 从 7 位地址设备读数据
    Status Read(uint8_t address, uint8_t *data, uint16_t length);

private:
    static Status WaitIdle(I2C_Regs *i2c);

    I2C_Regs *i2c_;
};

} // namespace drv

#endif // DRV_I2C_H
