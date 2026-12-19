/**
 * @file    dev_eeprom.cpp
 * @author  lyh
 * @date    2026-12-19
 * @brief   24C32/24C64 系列 EEPROM 驱动实现
 */
#include "dev_eeprom.h"

#include <cstring>

#include "drv_systick.h"

namespace dev
{

Eeprom::Eeprom(drv::I2c &i2c, uint8_t device_address, uint16_t capacity)
    : i2c_(i2c),
      device_address_(device_address),
      capacity_(capacity)
{
}

namespace
{

// 总 MAGIC NUMBER, 长度 20 字节; 字符串字面量末尾自动补 0 并零填充到 20 字节
constexpr char kMagicNumber[Eeprom::kMagicSize] = "xiatingiloveyou\n";

} // namespace

bool Eeprom::CheckMagic()
{
    uint8_t magic[kMagicSize] = {};
    if (Read(0, magic, kMagicSize) != drv::I2c::Status::kOk)
    {
        magic_valid_ = false;
        return false;
    }

    magic_valid_ = (std::memcmp(magic, kMagicNumber, kMagicSize) == 0);
    return magic_valid_;
}

drv::I2c::Status Eeprom::Read(uint16_t address, uint8_t *data, uint16_t length)
{
    if (data == nullptr || length == 0u ||
        static_cast<uint32_t>(address) + length > capacity_)
    {
        return drv::I2c::Status::kError;
    }

    // 先写 2 字节字地址设置 EEPROM 内部地址指针, 再读数据
    const uint8_t address_bytes[2] = {
        static_cast<uint8_t>(address >> 8),
        static_cast<uint8_t>(address & 0xFFu),
    };
    drv::I2c::Status status =
        i2c_.Write(device_address_, address_bytes, sizeof(address_bytes));
    if (status != drv::I2c::Status::kOk)
    {
        return status;
    }

    return i2c_.Read(device_address_, data, length);
}

drv::I2c::Status Eeprom::Write(uint16_t address, const uint8_t *data, uint16_t length)
{
    if (!magic_valid_ || data == nullptr || length == 0u ||
        address < kProtectedBytes ||
        static_cast<uint32_t>(address) + length > capacity_)
    {
        return drv::I2c::Status::kError;
    }

    uint16_t offset = 0;
    while (offset < length)
    {
        const uint16_t current_address = static_cast<uint16_t>(address + offset);
        const uint16_t page_remaining =
            static_cast<uint16_t>(kPageSize - (current_address % kPageSize));
        const uint16_t remaining = static_cast<uint16_t>(length - offset);
        const uint16_t chunk = (remaining < page_remaining) ? remaining : page_remaining;

        // 一帧 = 2 字节字地址 + 本页数据
        uint8_t frame[2 + kPageSize];
        frame[0] = static_cast<uint8_t>(current_address >> 8);
        frame[1] = static_cast<uint8_t>(current_address & 0xFFu);
        for (uint16_t i = 0; i < chunk; ++i)
        {
            frame[2 + i] = data[offset + i];
        }

        const drv::I2c::Status status =
            i2c_.Write(device_address_, frame, static_cast<uint16_t>(2 + chunk));
        if (status != drv::I2c::Status::kOk)
        {
            return status;
        }

        // 等内部编程完成, 再进行下一页/下一次访问
        SysTick_DelayMs(kWriteCycleMs);
        offset = static_cast<uint16_t>(offset + chunk);
    }

    return drv::I2c::Status::kOk;
}

} // namespace dev
