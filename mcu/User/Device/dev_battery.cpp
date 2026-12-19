/**
 * @file    dev_battery.cpp
 * @author  lyh
 * @date    2026-12-19
 * @brief   电池电压采样实现
 */
#include "dev_battery.h"

#include "ti_msp_dl_config.h"

namespace dev
{

void Battery::Init()
{
    // 1/11 分压源阻抗较高, 采样窗口需足够长才能把采样电容充满
    // 32 MHz 采样时钟下 500 周期约 15.6 us
    DL_ADC12_disableConversions(ADC_PWR_INST);
    DL_ADC12_setSampleTime0(ADC_PWR_INST, 500);
    DL_ADC12_enableConversions(ADC_PWR_INST);

    sample_count_ = 0;
    sample_index_ = 0;
    sum_ = 0.0f;
    voltage_ = 0.0f;
    level_ = 0;
}

void Battery::SetAverageWindow(uint16_t samples)
{
    if (samples < 1u)
    {
        samples = 1u;
    }
    else if (samples > kMaxWindow)
    {
        samples = kMaxWindow;
    }

    window_size_ = samples;
    sample_count_ = 0;
    sample_index_ = 0;
    sum_ = 0.0f;
}

void Battery::Read()
{
    // 单次转换: 启动后等待 BUSY 清零, 再取 12 位结果
    DL_ADC12_startConversion(ADC_PWR_INST);
    while ((DL_ADC12_getStatus(ADC_PWR_INST) & DL_ADC12_STATUS_CONVERSION_ACTIVE) != 0u)
    {
    }
    const uint16_t raw =
        DL_ADC12_getMemResult(ADC_PWR_INST, ADC_PWR_ADCMEM_0);
    DL_ADC12_enableConversions(ADC_PWR_INST);

    // 参考电压 VDDA(3.3V), 12 位满量程 4095
    const float pin_voltage =
        static_cast<float>(raw) * ADC_PWR_ADCMEM_0_REF_VOLTAGE_V / 4095.0f;
    const float sample_voltage = pin_voltage * kDividerRatio;

    // 滑动窗口均值, 抑制 ADC 噪声与电机负载引起的电压抖动
    if (sample_count_ < window_size_)
    {
        sample_count_++;
    }
    else
    {
        sum_ -= samples_[sample_index_];
    }
    samples_[sample_index_] = sample_voltage;
    sum_ += sample_voltage;
    sample_index_ = static_cast<uint16_t>((sample_index_ + 1u) % window_size_);
    voltage_ = (sample_count_ > 0u) ? (sum_ / static_cast<float>(sample_count_)) : 0.0f;

    float percentage =
        (voltage_ - kEmptyVoltage) / (kFullVoltage - kEmptyVoltage) * 100.0f;
    if (percentage >= 100.0f)
    {
        level_ = 100;
    }
    else if (percentage <= 0.0f)
    {
        level_ = 0;
    }
    else
    {
        level_ = static_cast<uint8_t>(percentage + 0.5f);
    }
}

} // namespace dev
