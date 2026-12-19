/**
 * @file    dev_battery.h
 * @author  lyh
 * @date    2026-12-19
 * @brief   电池电压采样: ADC_PWR(PA27) 经 1/11 分压测量输入电源
 */
#ifndef DEV_BATTERY_H
#define DEV_BATTERY_H

#include <cstdint>

namespace dev
{

class Battery
{
public:
    // 配置 ADC 采样时间; 必须在 SYSCFG_DL_init() 之后、Read() 之前调用一次
    void Init();

    // 设置均值滤波窗口大小(采样点数), 范围 1~kMaxWindow; 会清空历史采样
    void SetAverageWindow(uint16_t samples);

    // 采样一次并更新电压与电量; 需先调用 Init()
    void Read();

    // 最近一次滤波后的电池电压, V
    float GetVoltage() const { return voltage_; }

    // 最近一次采样算出的电量, 0~100; 3S 锂电标准: 9.0V 为 0%, 12.6V 及以上为 100%
    uint8_t GetLevel() const { return level_; }

private:
    static constexpr float kEmptyVoltage = 9.0f;    // 3S 截止电压 3.0V/节, V
    static constexpr float kFullVoltage = 12.6f;    // 3S 满电电压 4.2V/节, V
    static constexpr float kDividerRatio = 11.0f;   // 1/11 分压, 还原输入电压乘 11
    static constexpr uint16_t kMaxWindow = 32;      // 均值滤波最大窗口数

    float samples_[kMaxWindow] = {};   // 电压滑动窗口
    uint16_t window_size_ = 8;         // 当前窗口大小, 100ms 采样下默认平均 0.8s
    uint16_t sample_count_ = 0;        // 窗口内已有采样数
    uint16_t sample_index_ = 0;        // 下一次写入位置
    float sum_ = 0.0f;                 // 窗口内电压和
    float voltage_ = 0.0f;             // 均值滤波后的电池电压, V
    uint8_t level_ = 0;                // 电量百分比, 0~100
};

} // namespace dev

#endif // DEV_BATTERY_H
