/**
 * @file    dev_eeprom.h
 * @author  lyh
 * @date    2026-12-19
 * @brief   24C32/24C64 系列 I2C EEPROM 设备驱动: 16 位地址、页写
 *
 * 前 20 字节为总 MAGIC NUMBER, 上电调用 CheckMagic() 判断是否为目标 EEPROM;
 * 前 kProtectedBytes 字节全部保留, 驱动拒绝对该区域的写入;
 * 应用数据区从偏移 kProtectedBytes 开始。
 */
#ifndef DEV_EEPROM_H
#define DEV_EEPROM_H

#include <cstdint>

#include "drv_i2c.h"

namespace dev
{

class Eeprom
{
public:
    // 前 32 字节为保留区(大于板上已有的约 20 字节), 禁止写入
    static constexpr uint16_t kMagicSize = 20;       // 总 MAGIC NUMBER 长度, 字节
    static constexpr uint16_t kProtectedBytes = 32;

    /**
     * @brief 构造
     * @param i2c 已初始化的 I2C 驱动
     * @param device_address 7 位器件地址, 默认 0x50
     * @param capacity 总容量, 字节; 24C32 为 4096, 24C64 为 8192
     */
    explicit Eeprom(drv::I2c &i2c, uint8_t device_address = 0x50,
                    uint16_t capacity = 4096);

    Eeprom() = delete;
    Eeprom(const Eeprom &) = delete;

    /**
     * @brief 上电自检: 读取前 20 字节并与总 MAGIC NUMBER 比较
     * @return true 是目标 EEPROM; 失败后 IsMagicValid() 为 false, Write() 被拒绝
     */
    bool CheckMagic();

    // 最近一次 CheckMagic() 的结果
    bool IsMagicValid() const { return magic_valid_; }

    /**
     * @brief 从指定地址读取数据
     * @param address 字节地址
     * @param data 输出缓冲
     * @param length 读取长度
     * @return kOk 成功; 失败返回底层 I2C 错误
     */
    drv::I2c::Status Read(uint16_t address, uint8_t *data, uint16_t length);

    /**
     * @brief 从指定地址写入数据, 自动按页拆分并等待写入周期
     * @param address 字节地址, 必须 >= kProtectedBytes
     * @param data 待写数据
     * @param length 写入长度
     * @return kOk 成功; kError 参数非法或写入失败
     */
    drv::I2c::Status Write(uint16_t address, const uint8_t *data, uint16_t length);

    uint16_t GetCapacity() const { return capacity_; }

private:
    static constexpr uint16_t kPageSize = 32;     // 24C32/64 每页 32 字节
    static constexpr uint32_t kWriteCycleMs = 10; // 页面写入等待时间, ms

    drv::I2c &i2c_;
    uint8_t device_address_;
    uint16_t capacity_;
    bool magic_valid_ = false;   // 上电 MAGIC 校验结果
};

} // namespace dev

#endif // DEV_EEPROM_H
