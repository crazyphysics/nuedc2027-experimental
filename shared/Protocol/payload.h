/**
* @file payload.h
* @author lyh
* @date 2026-11-02
* @brief 车上下位机业务载荷结构体
*
* 所有结构体按 1 字节对齐, 字段顺序即线上字节顺序(小端)。
* 物理量直接使用 IEEE 754 单精度浮点(binary32)传输, 单位统一为国际单位制:
* 线速度/编码器速度 m/s, 角速度 rad/s, 加速度 m/s^2。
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
constexpr uint8_t kPeriphEeprom     = 1 << 6;  // bit6: EEPROM
// bit7 预留

// LED 点灯测试位定义
constexpr uint8_t kLedTestPwr1      = 1 << 0;  // bit0: 
constexpr uint8_t kLedTestPwr2      = 1 << 1;  // bit1: 
constexpr uint8_t kLedTestPwr3      = 1 << 2;  // bit2: 
constexpr uint8_t kLedTestUartComm  = 1 << 3;  // bit3: 
constexpr uint8_t kLedTestUartSpp   = 1 << 4;  // bit4: 

#pragma pack(push, 1)

/**
 * @brief 上行: 运动传感数据, 32 B
 */
struct MotionSensing
{
    float encoder_left_velocity;   // 左编码器速度, m/s
    float encoder_right_velocity;  // 右编码器速度, m/s
    float imu_accel_x;             // IMU 加速度 X, m/s^2
    float imu_accel_y;             // IMU 加速度 Y, m/s^2
    float imu_accel_z;             // IMU 加速度 Z, m/s^2
    float imu_gyro_x;              // IMU 角速度 X, rad/s
    float imu_gyro_y;              // IMU 角速度 Y, rad/s
    float imu_gyro_z;              // IMU 角速度 Z, rad/s
};

/**
 * @brief 上行: 运行状态, 12 B
 */
struct OperatingStatus
{
    uint8_t battery_level;            // 电池电量, 0~100
    uint8_t track_status;             // 循迹状态, 语义由上层定义
    uint8_t periph_status;            // 外设状态, kPeriph* 位或
    uint8_t running_status;           // 运行状态, 语义由上层定义
    float target_linear_velocity;     // 目标线速度, m/s
    float target_angular_velocity;    // 目标角速度, rad/s
};

/**
 * @brief 下行: 控制指令, 8 B
 */
struct ControlCommand
{
    float linear_velocity;   // 目标线速度, m/s
    float angular_velocity;  // 目标角速度, rad/s
};

/**
 * @brief 下行: 点灯测试, 1 B
 */
struct LedTest
{
    uint8_t led_mask;   // LED 掩码
};

#pragma pack(pop)

static_assert(sizeof(float) == 4, "payload requires 32-bit IEEE 754 float");
static_assert(sizeof(MotionSensing) == 32, "MotionSensing layout changed");
static_assert(sizeof(OperatingStatus) == 12, "OperatingStatus layout changed");
static_assert(offsetof(OperatingStatus, target_linear_velocity) == 4,
              "OperatingStatus layout changed");
static_assert(offsetof(OperatingStatus, target_angular_velocity) == 8,
              "OperatingStatus layout changed");
static_assert(sizeof(ControlCommand) == 8, "ControlCommand layout changed");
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
