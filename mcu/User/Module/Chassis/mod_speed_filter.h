/**
 * @file    mod_speed_filter.h
 * @brief   速度信号滤波器: 支持直通 / EMA / 中值策略, 各策略独立配置
 */
#ifndef MOD_SPEED_FILTER_H
#define MOD_SPEED_FILTER_H

#include <cstdint>

namespace mod
{

class SpeedFilter
{
public:
    // 滤波策略
    enum class Strategy : uint8_t
    {
        kNone = 0,  // 直通, 不滤波
        kEma,       // 一阶指数滑动平均
        kMedian,    // 中值滤波, 适合剔除孤立尖峰毛刺
    };

    // EMA 配置
    struct EmaConfig
    {
        float alpha = 0.3f;   // 平滑系数 (0, 1], 越小越平滑但相位滞后越大
    };

    // 中值滤波配置
    struct MedianConfig
    {
        uint8_t order = 3;    // 窗口点数, 奇数, 1 ~ kMaxMedianOrder
    };

    // 完整滤波配置
    struct Config
    {
        Strategy strategy = Strategy::kMedian;
        EmaConfig ema{};
        MedianConfig median{};
    };

    // 中值滤波窗口最大点数
    static constexpr uint8_t kMaxMedianOrder = 7;

    SpeedFilter() = default;

    /**
     * @brief 构造并按配置初始化
     * @param config 滤波配置
     */
    explicit SpeedFilter(const Config &config);

    /**
     * @brief 按配置初始化/重置滤波器状态
     * @param config 滤波配置; 非法参数会被修正(alpha 限 0~1, order 取奇数并限幅)
     */
    void Init(const Config &config);

    /**
     * @brief 重置滤波状态
     * @param initial 初始输出值
     */
    void Reset(float initial = 0.0f);

    /**
     * @brief 输入一个采样, 返回滤波后的值
     * @param input 本次采样
     * @return 滤波输出
     */
    float Update(float input);

    // 最近一次滤波输出
    float GetValue() const { return output_; }

    // 当前使用的策略
    Strategy GetStrategy() const { return config_.strategy; }

private:
    float UpdateEma(float input);
    float UpdateMedian(float input);

    Config config_{};
    float output_ = 0.0f;
    float median_buf_[kMaxMedianOrder] = {};
    uint8_t median_index_ = 0;
};

} // namespace mod

#endif // MOD_SPEED_FILTER_H
