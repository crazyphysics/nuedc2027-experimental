/**
* @file imu.h
* @author lyh
* @date 2026-10-30
* @brief IMU 读取包装
*
* 只负责从用户回调取得 ImuSample, 不做滤波或零偏补偿。
*/

#ifndef LOCATOR_SENSOR_IMU_H_
#define LOCATOR_SENSOR_IMU_H_

#include "locator/sensor/source.h"
#include "locator/sensor/types.h"

namespace locator::sensor
{

/**
 * @brief IMU 具名包装, 语义上区分于编码器
 *
 * 与 Source<ImuSample> 完全相同, 仅用于接口可读性。
 */
class Imu : public Source<ImuSample>
{
public:
    using Source<ImuSample>::Source;
};

} // namespace locator::sensor

#endif
