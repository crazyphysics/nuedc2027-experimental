/**
 * @file    mod_speed_filter.cpp
 * @brief   速度信号滤波器实现
 */
#include "mod_speed_filter.h"

namespace mod
{

SpeedFilter::SpeedFilter(const Config &config)
{
    Init(config);
}

void SpeedFilter::Init(const Config &config)
{
    config_ = config;

    // 修正非法配置
    if (!(config_.ema.alpha > 0.0f))
    {
        config_.ema.alpha = 1.0f;
    }
    if (config_.ema.alpha > 1.0f)
    {
        config_.ema.alpha = 1.0f;
    }

    uint8_t order = config_.median.order;
    if (order < 1u)
    {
        order = 1u;
    }
    if (order > kMaxMedianOrder)
    {
        order = kMaxMedianOrder;
    }
    if ((order & 1u) == 0u)
    {
        // 中值窗口取奇数点数
        order = (order < kMaxMedianOrder) ? static_cast<uint8_t>(order + 1u)
                                          : static_cast<uint8_t>(order - 1u);
    }
    config_.median.order = order;

    Reset(0.0f);
}

void SpeedFilter::Reset(float initial)
{
    output_ = initial;
    median_index_ = 0;
    for (uint8_t i = 0; i < kMaxMedianOrder; ++i)
    {
        median_buf_[i] = initial;
    }
}

float SpeedFilter::Update(float input)
{
    switch (config_.strategy)
    {
    case Strategy::kEma:
        return UpdateEma(input);

    case Strategy::kMedian:
        return UpdateMedian(input);

    case Strategy::kNone:
    default:
        output_ = input;
        return output_;
    }
}

float SpeedFilter::UpdateEma(float input)
{
    output_ += config_.ema.alpha * (input - output_);
    return output_;
}

float SpeedFilter::UpdateMedian(float input)
{
    const uint8_t order = config_.median.order;

    median_buf_[median_index_] = input;
    median_index_ = static_cast<uint8_t>((median_index_ + 1u) % order);

    // 拷贝窗口并做插入排序, 取中间值
    float sorted[kMaxMedianOrder];
    for (uint8_t i = 0; i < order; ++i)
    {
        sorted[i] = median_buf_[i];
    }

    for (uint8_t i = 1u; i < order; ++i)
    {
        const float key = sorted[i];
        int8_t j = static_cast<int8_t>(i) - 1;
        while (j >= 0 && sorted[j] > key)
        {
            sorted[j + 1] = sorted[j];
            --j;
        }
        sorted[j + 1] = key;
    }

    output_ = sorted[order / 2u];
    return output_;
}

} // namespace mod
