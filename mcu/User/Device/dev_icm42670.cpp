/**
* @file dev_icm42670.cpp
* @author lyh
* @date 2026-10-24
* @brief ICM-42670-P 驱动实现: 4 线 SPI 阻塞收发
*
* 初始化流程:
*     软复位(0x02=0x04) -> 等 2ms -> 切 4 线(0x01=0x04) -> 读 WHO_AM_I
*     -> 逐条写配置 -> 最后写 PWR_MGMT0 -> 等 60ms -> Ready
*
* 上电时器件 SPI 可能仍是 3 线模式, 所以切换 4 线的写命令必须在读 WHO_AM_I
* 之前发出; 3 线模式下写命令仍然走 SDIO, 可以正常接收。
*
* PWR_MGMT0 特意放在配置序列最后: 手册要求 OFF->ON 后 200us 内不能再写寄存器,
* 而陀螺仪 ON 后至少要保持 45ms, 用一次 60ms 等待同时满足两条。
*/
#include "dev_icm42670.h"

#include "drv_systick.h"

namespace
{

// SPI 读命令位
constexpr uint8_t kReadBit = 0x80;

// 用户 bank 0 寄存器
constexpr uint8_t kRegDeviceConfig = 0x01;
constexpr uint8_t kRegSignalPathReset = 0x02;
constexpr uint8_t kRegTempData1 = 0x09; // 0x09..0x16 共 14 字节: 温度 + 加速度 + 陀螺仪
constexpr uint8_t kRegPwrMgmt0 = 0x1F;
constexpr uint8_t kRegGyroConfig0 = 0x20;
constexpr uint8_t kRegAccelConfig0 = 0x21;
constexpr uint8_t kRegWhoAmI = 0x75;

// 寄存器值
constexpr uint8_t kSoftReset = 0x04;        // SIGNAL_PATH_RESET.SOFT_RESET_DEVICE_CONFIG
constexpr uint8_t kSpi4WireMode0 = 0x04;    // DEVICE_CONFIG: 4 线 + Mode 0
constexpr uint8_t kPwrGyroLn = 0x0C;        // GYRO_MODE = 11b
constexpr uint8_t kPwrAccelLn = 0x03;       // ACCEL_MODE = 11b

// 时序要求换算成毫秒
constexpr uint32_t kResetDelayMs = 2;     // 软复位后
constexpr uint32_t kModeSwitchDelayMs = 1; // 切 4 线后
constexpr uint32_t kPowerOnDelayMs = 60;  // PWR_MGMT0 之后(手册要求 >=45ms)

constexpr float kPi = 3.14159265358979323846f;
constexpr float kGravity = 9.80665f;

// 量程 -> 灵敏度, 下标与 GyroFullScale / AccelFullScale 的数值一致
constexpr float kGyroLsbPerDps[4] = {16.4f, 32.8f, 65.5f, 131.0f};
constexpr float kAccelLsbPerG[4] = {2048.0f, 4096.0f, 8192.0f, 16384.0f};

} // namespace

namespace dev
{

ICM42670::ICM42670(drv::Spi &spi)
    : spi_(spi)
{
}

ICM42670::Status ICM42670::Init(const Configuration &config)
{
    config_ = config;
    UpdateScales();

    ready_ = false;
    new_data_ = false;
    status_ = Status::kOk;

    // 软复位; 此时器件可能仍在 3 线模式, 写命令经 SDIO 仍然有效
    if (!WriteReg(kRegSignalPathReset, kSoftReset))
    {
        return Fail(Status::kError);
    }
    SysTick_DelayMs(kResetDelayMs);

    // 先切到 4 线, 之后的读才能从 MISO 收到数据
    if (!WriteReg(kRegDeviceConfig, kSpi4WireMode0))
    {
        return Fail(Status::kError);
    }
    SysTick_DelayMs(kModeSwitchDelayMs);

    uint8_t who_am_i = 0;
    if (!ReadReg(kRegWhoAmI, who_am_i))
    {
        return Fail(Status::kError);
    }
    if (who_am_i != kWhoAmIValue)
    {
        ready_ = false;
        status_ = Status::kDeviceMismatch;
        return status_;
    }

    // 不使用 DRDY 中断, 只配量程与输出速率
    const uint8_t odr = static_cast<uint8_t>(config_.odr);
    const uint8_t gyro_config = static_cast<uint8_t>(
        (static_cast<uint8_t>(config_.gyro_fs) << 5) | (odr & 0x0F));
    const uint8_t accel_config = static_cast<uint8_t>(
        (static_cast<uint8_t>(config_.accel_fs) << 5) | (odr & 0x0F));

    if (!WriteReg(kRegGyroConfig0, gyro_config) ||
        !WriteReg(kRegAccelConfig0, accel_config))
    {
        return Fail(Status::kError);
    }

    // 必须最后写: OFF->ON 之后 200us 内不允许再写寄存器
    const uint8_t pwr = static_cast<uint8_t>(
        (config_.enable_gyro ? kPwrGyroLn : 0x00) |
        (config_.enable_accel ? kPwrAccelLn : 0x00));
    if (!WriteReg(kRegPwrMgmt0, pwr))
    {
        return Fail(Status::kError);
    }
    SysTick_DelayMs(kPowerOnDelayMs);

    ready_ = true;
    status_ = Status::kOk;
    return Status::kOk;
}

ICM42670::Status ICM42670::Read()
{
    if (!ready_)
    {
        return Status::kNotReady;
    }

    // 首字节是读命令, 其余字节打 0 提供时钟
    tx_[0] = static_cast<uint8_t>(kReadBit | kRegTempData1);
    for (uint8_t i = 1; i < kFrameLen; ++i)
    {
        tx_[i] = 0x00;
    }

    if (spi_.TransmitReceive(tx_, rx_, kFrameLen) != drv::Spi::Status::Ok)
    {
        status_ = Status::kError;
        return status_;
    }

    ParseData(rx_);
    status_ = Status::kOk;
    return Status::kOk;
}

bool ICM42670::GetData(Data &out)
{
    if (!new_data_)
    {
        return false;
    }

    out = data_;
    new_data_ = false;
    return true;
}

ICM42670::Status ICM42670::ReadRegister(uint8_t reg, uint8_t &value)
{
    if (!ReadReg(reg, value))
    {
        return Status::kError;
    }
    return Status::kOk;
}

ICM42670::Status ICM42670::WriteRegister(uint8_t reg, uint8_t value)
{
    if (!WriteReg(reg, value))
    {
        return Status::kError;
    }
    return Status::kOk;
}

bool ICM42670::WriteReg(uint8_t reg, uint8_t value)
{
    tx_[0] = static_cast<uint8_t>(reg & 0x7F);
    tx_[1] = value;

    return spi_.Transmit(tx_, 2) == drv::Spi::Status::Ok;
}

bool ICM42670::ReadReg(uint8_t reg, uint8_t &value)
{
    tx_[0] = static_cast<uint8_t>(kReadBit | (reg & 0x7F));
    tx_[1] = 0x00;

    if (spi_.TransmitReceive(tx_, rx_, 2) != drv::Spi::Status::Ok)
    {
        return false;
    }

    // rx_[0] 是命令回显
    value = rx_[1];
    return true;
}

ICM42670::Status ICM42670::Fail(Status status)
{
    ready_ = false;
    status_ = status;
    return status_;
}

void ICM42670::UpdateScales()
{
    const uint8_t gyro_fs = static_cast<uint8_t>(config_.gyro_fs) & 0x03;
    const uint8_t accel_fs = static_cast<uint8_t>(config_.accel_fs) & 0x03;

    gyro_scale_ = (kPi / 180.0f) / kGyroLsbPerDps[gyro_fs];
    accel_scale_ = kGravity / kAccelLsbPerG[accel_fs];
}

void ICM42670::ParseData(const uint8_t *rx)
{
    // rx[0] 是命令回显, 数据从 rx[1] 开始, 高字节在前
    data_.temp = static_cast<float>(Be16(&rx[1])) / 128.0f + 25.0f;
    data_.ax = static_cast<float>(Be16(&rx[3])) * accel_scale_;
    data_.ay = static_cast<float>(Be16(&rx[5])) * accel_scale_;
    data_.az = static_cast<float>(Be16(&rx[7])) * accel_scale_;
    data_.gx = static_cast<float>(Be16(&rx[9])) * gyro_scale_;
    data_.gy = static_cast<float>(Be16(&rx[11])) * gyro_scale_;
    data_.gz = static_cast<float>(Be16(&rx[13])) * gyro_scale_;
    data_.tick_ms = static_cast<uint32_t>(SysTick_GetCurrentTimeMs());

    new_data_ = true;
}

int16_t ICM42670::Be16(const uint8_t *p)
{
    return static_cast<int16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}

} // namespace dev
