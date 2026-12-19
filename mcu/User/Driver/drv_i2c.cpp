/**
 * @file    drv_i2c.cpp
 * @author  lyh
 * @date    2026-12-19
 * @brief   I2C 控制器阻塞轮询实现
 */
#include "drv_i2c.h"

namespace drv
{

namespace
{

constexpr uint32_t kTimeoutLoops = 200000u;

} // namespace

I2c::I2c(I2C_Regs *i2c)
    : i2c_(i2c)
{
}

void I2c::Init()
{
    // SysConfig 打开了多个中断源, 轮询驱动不使用中断, 关闭避免空转进 ISR
    DL_I2C_disableInterrupt(i2c_,
                            DL_I2C_INTERRUPT_CONTROLLER_ARBITRATION_LOST |
                            DL_I2C_INTERRUPT_CONTROLLER_NACK |
                            DL_I2C_INTERRUPT_CONTROLLER_RXFIFO_TRIGGER |
                            DL_I2C_INTERRUPT_CONTROLLER_RX_DONE |
                            DL_I2C_INTERRUPT_CONTROLLER_TX_DONE);
    DL_I2C_flushControllerTXFIFO(i2c_);
    DL_I2C_flushControllerRXFIFO(i2c_);
}

I2c::Status I2c::WaitIdle(I2C_Regs *i2c)
{
    for (uint32_t i = 0; i < kTimeoutLoops; ++i)
    {
        if ((DL_I2C_getControllerStatus(i2c) &
             DL_I2C_CONTROLLER_STATUS_BUSY_BUS) == 0u)
        {
            return Status::kOk;
        }
    }
    return Status::kTimeout;
}

I2c::Status I2c::Write(uint8_t address, const uint8_t *data, uint16_t length)
{
    if (data == nullptr || length == 0u)
    {
        return Status::kError;
    }

    if (WaitIdle(i2c_) != Status::kOk)
    {
        return Status::kTimeout;
    }

    DL_I2C_flushControllerTXFIFO(i2c_);
    DL_I2C_flushControllerRXFIFO(i2c_);

    uint16_t sent = 0;
    sent += DL_I2C_fillControllerTXFIFO(i2c_, data, length);
    DL_I2C_startControllerTransfer(i2c_, address,
                                   DL_I2C_CONTROLLER_DIRECTION_TX, length);

    for (uint32_t i = 0; i < kTimeoutLoops; ++i)
    {
        const uint32_t status = DL_I2C_getControllerStatus(i2c_);
        if ((status & DL_I2C_CONTROLLER_STATUS_ERROR) != 0u)
        {
            DL_I2C_resetControllerTransfer(i2c_);
            return Status::kError;
        }

        if (sent < length)
        {
            sent += DL_I2C_fillControllerTXFIFO(i2c_, data + sent, length - sent);
        }

        if ((status & DL_I2C_CONTROLLER_STATUS_BUSY) == 0u && sent >= length)
        {
            return Status::kOk;
        }
    }

    DL_I2C_resetControllerTransfer(i2c_);
    return Status::kTimeout;
}

I2c::Status I2c::Read(uint8_t address, uint8_t *data, uint16_t length)
{
    if (data == nullptr || length == 0u)
    {
        return Status::kError;
    }

    if (WaitIdle(i2c_) != Status::kOk)
    {
        return Status::kTimeout;
    }

    DL_I2C_flushControllerRXFIFO(i2c_);
    DL_I2C_startControllerTransfer(i2c_, address,
                                   DL_I2C_CONTROLLER_DIRECTION_RX, length);

    uint16_t received = 0;
    for (uint32_t i = 0; i < kTimeoutLoops; ++i)
    {
        const uint32_t status = DL_I2C_getControllerStatus(i2c_);
        if ((status & DL_I2C_CONTROLLER_STATUS_ERROR) != 0u)
        {
            DL_I2C_resetControllerTransfer(i2c_);
            return Status::kError;
        }

        while (!DL_I2C_isControllerRXFIFOEmpty(i2c_) && received < length)
        {
            data[received++] = DL_I2C_receiveControllerData(i2c_);
        }

        if (received >= length)
        {
            return Status::kOk;
        }

        if ((status & DL_I2C_CONTROLLER_STATUS_BUSY) == 0u)
        {
            break;
        }
    }

    DL_I2C_resetControllerTransfer(i2c_);
    return (received == length) ? Status::kOk : Status::kTimeout;
}

} // namespace drv
