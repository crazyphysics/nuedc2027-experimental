/**
* @file types.h
* @author lyh
* @date 2026-10-30
* @brief 传感器样本类型
*
* 只定义已经换算到 BODY 坐标系、SI 单位的样本, 不包含任何硬件访问。
* 具体驱动在读取回调内完成原始数据到本结构的转换。
*/

#ifndef LOCATOR_SENSOR_TYPES_H_
#define LOCATOR_SENSOR_TYPES_H_

#include <cstdint>

namespace locator::sensor
{

/**
 * @brief 编码器正运动学输出 (BODY 坐标系)
 *
 * 读取回调填好本结构后返回 true; 任何一项无效时应返回 false 而不是填 0,
 * 以便定位层区分"真实静止"和"读数失败"。
 */
struct EncoderSample
{
    float vx = 0.0f;             // 前后方向速度 (m/s), 用于平移积分
    // 左右方向速度保留字段以兼容读取回调; 两状态模型不使用该值。
    float vy = 0.0f;
    // 轮速推算的角速度: 只用于静止检测, **不作为航向观测**（转弯时会因滑移偏大）。
    float omega = 0.0f;
    std::uint32_t timestamp_us = 0;
};

/**
 * @brief IMU 平面运动相关量 (BODY 坐标系)
 *
 * ax/ay 是加速度计的**原始比力**（含重力分量），不做重力补偿：
 * 静止水平放置时 z 轴读数约为 +9.81 m/s²，x/y 在近水平姿态下近似为平面加速度。
 * 若车辆存在明显俯仰/侧倾，x/y 会混入 9.81·sin(倾角) 的重力泄漏
 * （1° 约 0.17 m/s²），需要上层自行决定是否补偿。
 * 若传感器安装存在旋转外参，原始轴向到 BODY 的变换也由读取回调完成。
 *
 * gz 保留陀螺仪零偏: 运动时作为航向积分输入，静止时作为零偏观测。
 * ax/ay 不参与两状态模型。
 *
 * 时间戳用于调试与后续的多速率融合, 当前定位器使用 Step(dt) 的显式周期。
 */
struct ImuSample
{
    float ax = 0.0f;             // 前后方向比力 (m/s^2, 原始值, 含重力)
    float ay = 0.0f;             // 左右方向比力 (m/s^2, 原始值, 含重力)
    float gz = 0.0f;             // 绕 Z 轴角速度 (rad/s)
    std::uint32_t timestamp_us = 0;
};

} // namespace locator::sensor

#endif
