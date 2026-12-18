/**
* @file payload.h
* @author lyh
* @date 2026-11-02
* @brief 车上下位机业务载荷结构体
*
* 所有结构体按 1 字节对齐, 字段顺序即线上字节顺序(小端)。
* 缩放系数均为 1 LSB: 线速度/编码器速度单位为 mm/s,
* 角速度单位为 mrad/s, 加速度单位为 mm/s^2。
*/
#ifndef PAYLOAD_H
#define PAYLOAD_H

#include <cstddef>
#include <cstdint>

#include "frame.h"

namespace proto
{

// periph_status 位定义: 置 1 表示对应外设正常
constexpr uint8_t kPeriphImu        = 1 << 0;  // bit0: IMU
constexpr uint8_t kPeriphComm0      = 1 << 1;  // bit1: 通信口 0
constexpr uint8_t kPeriphComm1      = 1 << 2;  // bit2: 通信口 1
constexpr uint8_t kPeriphCommSpp    = 1 << 3;  // bit3: 蓝牙 SPP 通信
constexpr uint8_t kPeriphMotorLeft  = 1 << 4;  // bit4: 左电机
constexpr uint8_t kPeriphMotorRight = 1 << 5;  // bit5: 右电机
constexpr uint8_t kPeriphReserved   = 1 << 6;  // bit6: 预留
// bit7 预留

// LED 点灯测试位定义
constexpr uint8_t kLedTestPwr1      = 1 << 0;  // bit0: 
constexpr uint8_t kLedTestPwr2      = 1 << 1;  // bit1: 
constexpr uint8_t kLedTestPwr3      = 1 << 2;  // bit2: 
constexpr uint8_t kLedTestUartComm  = 1 << 3;  // bit3: 
constexpr uint8_t kLedTestUartSpp   = 1 << 4;  // bit4: 

#pragma pack(push, 1)

/**
 * @brief 上行: 运动传感数据, 16 B
 */
struct MotionSensing
{
    int16_t encoder_left_velocity;   // 左编码器速度, mm/s
    int16_t encoder_right_velocity;  // 右编码器速度, mm/s
    int16_t imu_accel_x;             // IMU 加速度 X, mm/s^2
    int16_t imu_accel_y;             // IMU 加速度 Y, mm/s^2
    int16_t imu_accel_z;             // IMU 加速度 Z, mm/s^2
    int16_t imu_gyro_x;              // IMU 角速度 X, mrad/s
    int16_t imu_gyro_y;              // IMU 角速度 Y, mrad/s
    int16_t imu_gyro_z;              // IMU 角速度 Z, mrad/s
};

/**
 * @brief 上行: 运行状态, 8 B
 */
struct OperatingStatus
{
    uint8_t battery_level;            // 电池电量, 0~100
    uint8_t track_status;             // 循迹状态, 语义由上层定义
    uint8_t periph_status;            // 外设状态, kPeriph* 位或
    uint8_t running_status;           // 运行状态, 语义由上层定义
    int16_t target_linear_velocity;   // 目标线速度, mm/s
    int16_t target_angular_velocity;  // 目标角速度, mrad/s
};

/**
 * @brief 下行: 控制指令, 4 B
 */
struct ControlCommand
{
    int16_t linear_velocity;   // 目标线速度, mm/s
    int16_t angular_velocity;  // 目标角速度, mrad/s
};

/**
 * @brief 下行: 点灯测试, 1 B
 */
struct LedTest
{
    uint8_t led_mask;   // LED 掩码
};

#pragma pack(pop)

static_assert(sizeof(MotionSensing) == 16, "MotionSensing layout changed");
static_assert(sizeof(OperatingStatus) == 8, "OperatingStatus layout changed");
static_assert(offsetof(OperatingStatus, target_linear_velocity) == 4,
              "OperatingStatus layout changed");
static_assert(offsetof(OperatingStatus, target_angular_velocity) == 6,
              "OperatingStatus layout changed");
static_assert(sizeof(ControlCommand) == 4, "ControlCommand layout changed");
static_assert(sizeof(LedTest) == 1, "LedTest layout changed");

static_assert(sizeof(MotionSensing) <= kMaxPayloadSize,
              "MotionSensing exceeds max payload size");
static_assert(sizeof(OperatingStatus) <= kMaxPayloadSize,
              "OperatingStatus exceeds max payload size");
static_assert(sizeof(ControlCommand) <= kMaxPayloadSize,
              "ControlCommand exceeds max payload size");
static_assert(sizeof(LedTest) <= kMaxPayloadSize,
              "ControlCommand exceeds max payload size");

} // namespace proto

#endif // PAYLOAD_H
