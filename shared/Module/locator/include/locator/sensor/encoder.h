/**
* @file encoder.h
* @author lyh
* @date 2026-10-30
* @brief 编码器读取包装
*
* 只负责从用户回调取得 EncoderSample, 不做滤波、积分或标定。
*/

#ifndef LOCATOR_SENSOR_ENCODER_H_
#define LOCATOR_SENSOR_ENCODER_H_

#include "locator/sensor/source.h"
#include "locator/sensor/types.h"

namespace locator::sensor
{

/**
 * @brief 编码器具名包装, 语义上区分于 IMU
 *
 * 与 Source<EncoderSample> 完全相同, 仅用于接口可读性。
 */
class Encoder : public Source<EncoderSample>
{
public:
    using Source<EncoderSample>::Source;
};

} // namespace locator::sensor

#endif
