/**
* @file dev_icm42670.h
* @author lyh
* @date 2026-10-24
* @brief ICM-42670-P 六轴 IMU 驱动: 4 线 SPI, 阻塞读写
*
* 器件由 SysConfig 配好的 SPI_IMU(4 线 / Mode 0 / 8bit / MSB / 8 MHz)访问。
* 片选为普通 GPIO(PA12), 由 drv::Spi 在每笔事务期间自动拉低/释放。
*
* 本驱动全部为阻塞调用:
*      Init()  软复位 -> 切 4 线 -> 读 WHO_AM_I -> 写配置 -> 等上电稳定
*      Read()  一次 burst 读 温度 + 加速度 + 陀螺仪, 结果缓存到 data_
* 无 DMA、无中断、无状态机; Read() 放在主循环里调用即可。
*/
#ifndef DEV_ICM42670_H
#define DEV_ICM42670_H

#include "drv_spi.h"
#include "ti_msp_dl_config.h"

namespace dev
{

class ICM42670
{
public:
    // WHO_AM_I 固定值
    static constexpr uint8_t kWhoAmIValue = 0x67;

    // 所有接口的返回状态
    enum class Status : uint8_t
    {
        kOk = 0,          // 成功
        kBusy,            // SPI 忙(DMA/其他模块占用)
        kNotReady,        // 尚未初始化完成
        kDeviceMismatch,  // WHO_AM_I 不是 0x67
        kError,           // 参数非法 / 传输错误 / 超时
    };

    // 陀螺仪量程, 数值即 GYRO_CONFIG0[6:5]
    enum class GyroFullScale : uint8_t
    {
        kDps2000 = 0,
        kDps1000 = 1,
        kDps500 = 2,
        kDps250 = 3,
    };

    // 加速度计量程, 数值即 ACCEL_CONFIG0[6:5]
    enum class AccelFullScale : uint8_t
    {
        kG16 = 0,
        kG8 = 1,
        kG4 = 2,
        kG2 = 3,
    };

    // 输出速率, 数值即 ODR[3:0]
    enum class OutputDataRate : uint8_t
    {
        kHz1600 = 0x5,
        kHz800 = 0x6,
        kHz400 = 0x7,
        kHz200 = 0x8,
        kHz100 = 0x9,
        kHz50 = 0xA,
        kHz25 = 0xB,
        kHz12_5 = 0xC,
    };

    struct Configuration
    {
        GyroFullScale gyro_fs = GyroFullScale::kDps2000;
        AccelFullScale accel_fs = AccelFullScale::kG16;
        OutputDataRate odr = OutputDataRate::kHz100;

        bool enable_gyro = true;   // GYRO_MODE = 11b (Low Noise)
        bool enable_accel = true;  // ACCEL_MODE = 11b (Low Noise)
    };

    struct Data
    {
        // 真实物理量, SI 单位
        float gx, gy, gz; // rad/s
        float temp;       // 摄氏度
        float ax, ay, az; // m/s^2
        uint32_t tick_ms; // 本帧完成时的 SysTick_GetCurrentTimeMs()
    };

    /**
     * @brief 构造: 绑定 SPI 驱动
     * @param spi 已初始化好的 SPI 驱动, 片选由它管理
     */
    explicit ICM42670(drv::Spi &spi);

    ICM42670() = delete;
    ICM42670(const ICM42670 &) = delete;
    ICM42670 &operator=(const ICM42670 &) = delete;

    /**
     * @brief 阻塞初始化: 软复位 -> 切 4 线 -> WHO_AM_I -> 配置 -> 上电等待
     * @param config 常用配置, 带默认值
     * @return kOk 成功; kDeviceMismatch WHO_AM_I 不匹配; kError 传输失败
     * @note 全程约 65 ms(含上电等待), 请在 BspInit() 之后调用
     */
    Status Init(const Configuration &config);

    // 用默认配置初始化
    Status Init() { return Init(Configuration()); }

    /**
     * @brief 阻塞读取一次 0x09..0x16 burst(温度 + 加速度 + 陀螺仪)
     * @return kOk 成功; kNotReady 未初始化; kError 传输失败
     * @note 结果缓存到内部, 用 GetData() 取最新一帧
     */
    Status Read();

    // 取最新一帧, 没有新数据返回 false
    bool GetData(Data &out);

    bool IsReady() const { return ready_; }
    Status GetStatus() const { return status_; }

    /**
     * @brief 阻塞读一个寄存器, 仅供调试/标定
     * @param reg 寄存器地址
     * @param value 读出的值
     */
    Status ReadRegister(uint8_t reg, uint8_t &value);

    /**
     * @brief 阻塞写一个寄存器, 仅供调试/标定
     * @param reg 寄存器地址
     * @param value 写入值
     */
    Status WriteRegister(uint8_t reg, uint8_t value);

private:
    Status Fail(Status status);

    bool WriteReg(uint8_t reg, uint8_t value);
    bool ReadReg(uint8_t reg, uint8_t &value);
    void UpdateScales();
    void ParseData(const uint8_t *rx);
    static int16_t Be16(const uint8_t *p);

    drv::Spi &spi_;
    Configuration config_;

    bool ready_ = false;
    Status status_ = Status::kOk;

    // 当前量程对应的换算系数
    float gyro_scale_ = 0.0f;  // (rad/s)/LSB
    float accel_scale_ = 0.0f; // (m/s^2)/LSB

    Data data_ = {};
    bool new_data_ = false;

    // burst 读缓冲: 1 字节命令 + 14 字节数据
    static constexpr uint8_t kFrameLen = 15;
    uint8_t tx_[kFrameLen] = {};
    uint8_t rx_[kFrameLen] = {};
};

} // namespace dev

#endif
