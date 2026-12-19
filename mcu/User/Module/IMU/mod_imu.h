/**
 * @file    mod_imu.h
 * @author  lyh
 * @date    2026-12-19
 * @brief   IMU 业务层: 上电陀螺仪零偏校准、滤波接口与处理后六轴数据
 *
 * 本模块不操作 SPI/寄存器, 硬件读写由构造函数传入的 dev::ICM42670 完成;
 * 输入为设备层原始六轴数据, 输出为校准后的六轴数据。
 */
#ifndef MOD_IMU_H
#define MOD_IMU_H

#include <cstdint>

#include "dev_icm42670.h"

namespace mod
{

class Imu
{
public:
    // 上电校准采样帧数, 100 Hz ODR 下约 1 秒
    static constexpr uint16_t kCalibrationSamples = 100;

    /**
     * @brief 构造: 绑定 IMU 设备对象
     * @param imu 已由 BSP 创建、尚未初始化的 IMU 设备
     */
    explicit Imu(dev::ICM42670 &imu);

    Imu() = delete;
    Imu &operator=(const Imu &) = delete;

    /**
     * @brief 初始化设备并完成上电陀螺仪零偏校准, 期间需保持静止
     * @param config 设备量程与 ODR 配置
     * @return true 设备初始化且校准完成; false 超时或设备未就绪
     */
    bool Init(const dev::ICM42670::Configuration &config);

    /**
     * @brief 主循环轮询: 按 100 Hz 读取 IMU 并更新校准/滤波结果
     * @return true 本次产生了新的处理后数据
     */
    bool TaskLoop();

    // 是否已完成上电校准
    bool IsCalibrated() const { return calibrated_; }

    // 设备最近一次通信状态是否正常
    bool IsDeviceOk() const;

    // 最近一帧处理后的六轴数据; 未校准时为原始数据
    const dev::ICM42670::Data &GetData() const { return data_; }

    // 当前已采集的校准帧数, 0~kCalibrationSamples
    uint16_t GetCalibrationCount() const { return sample_count_; }

private:
    // 送入一帧原始数据: 校准期间累计陀螺仪零偏, 完成后输出校准数据
    void Update(const dev::ICM42670::Data &raw);

    // 预留滤波接口: 当前直接返回输入, 后续在此实现低通/融合
    static dev::ICM42670::Data ApplyFilter(const dev::ICM42670::Data &data);

    dev::ICM42670 &imu_;         // 绑定的 IMU 设备对象

    float gyro_bias_x_ = 0.0f;   // 陀螺仪 X 零偏, rad/s
    float gyro_bias_y_ = 0.0f;   // 陀螺仪 Y 零偏, rad/s
    float gyro_bias_z_ = 0.0f;   // 陀螺仪 Z 零偏, rad/s

    float sum_gx_ = 0.0f;        // 校准采样累加
    float sum_gy_ = 0.0f;
    float sum_gz_ = 0.0f;

    uint16_t sample_count_ = 0;  // 已采集校准帧数
    bool calibrated_ = false;    // 是否已完成校准
    uint32_t last_read_ms_ = 0;  // 上次采样时间, ms
    dev::ICM42670::Data data_ = {};   // 最近一帧处理后数据
};

} // namespace mod

#endif // MOD_IMU_H
