/**
 * @file    drv_buzzer.h
 * @author  lyh
 * @date    2026-11-20
 * @brief   蜂鸣器驱动: 抽象基类 + 有源/无源两个派生类
 *
 * BuzzerBase 是纯抽象类, 只放两种蜂鸣器都有的东西:
 *      响不响的状态、以及 Init() / On() / Off() / IsOn() 这套统一接口。
 *
 * 有源蜂鸣器 BuzzerActive (GPIO 控制):
 *      内部自带振荡电路, 给上直流电平就能响, 所以用 GPIO 直接开关。
 *
 * 无源蜂鸣器 BuzzerPassive (PWM 控制):
 *      必须由外部给方波才能发声, 用定时器 PWM 驱动, 发声频率 = PWM 频率:
 *          - PSC 固定不动(初始化时配好, 运行期不碰)
 *          - 只改 ARR(LOAD) 来改频率, 占空比恒为 50%
 *
 * MSPM0 侧的类型替换:
 *   GPIO_TypeDef* + uint16_t        -> GPIO_Regs* + uint32_t(DL_GPIO_PIN_x)
 *   TIM_HandleTypeDef* + TIM_CHANNEL -> GPTIMER_Regs* + DL_TIMER_CC_x_INDEX
 */
#ifndef DRV_BUZZER_H
#define DRV_BUZZER_H

#include "ti_msp_dl_config.h"

// 定时器计数时钟的来源频率。MSPM0 没有查询 BUSCLK 的 API, 默认取 CPUCLK_FREQ。
// 若定时器接在 ULP 域(BUSCLK 为 CPUCLK 的一半), 可在包含本头文件前定义该宏,
// 或运行时调用 BuzzerPassive::SetCounterClockHz() 覆盖。
#ifndef DRV_BUSCLK_HZ
#define DRV_BUSCLK_HZ CPUCLK_FREQ
#endif

namespace drv
{

/**
 * @brief 蜂鸣器基类: 只描述两种蜂鸣器共性的部分
 */
class BuzzerBase
{
public:
    virtual ~BuzzerBase() = default;

    // 一个蜂鸣器对象对应一份硬件, 不能拷贝
    BuzzerBase(const BuzzerBase &) = delete;
    BuzzerBase &operator=(const BuzzerBase &) = delete;

    // 初始化, 上电后默认不响
    virtual void Init() = 0;

    // 响 / 不响
    virtual void On() = 0;
    virtual void Off() = 0;

    // 当前是在响还是没响
    bool IsOn() const { return is_on_; }

protected:
    BuzzerBase() = default;

    bool is_on_ = false;
};

/**
 * @brief 有源蜂鸣器: GPIO 直接开关, 给电就响
 */
class BuzzerActive : public BuzzerBase
{
public:
    // 发声电平: 引脚为该电平时蜂鸣器响
    enum class Level
    {
        Low,
        High,
    };

    explicit BuzzerActive(GPIO_Regs *gpio_port, uint32_t gpio_pin,
                          Level level = Level::High)
        : gpio_port_(gpio_port), gpio_pin_(gpio_pin), level_(level)
    {}

    BuzzerActive() = delete;
    BuzzerActive(const BuzzerActive &) = delete;
    BuzzerActive &operator=(const BuzzerActive &) = delete;

    void Init() override;
    void On() override;
    void Off() override;

protected:
    GPIO_Regs *gpio_port_;
    uint32_t gpio_pin_;
    Level level_;

    // 发声 / 静音 对应的引脚电平
    bool GetOnState() const;
    bool GetOffState() const;
};

/**
 * @brief 无源蜂鸣器: 定时器 PWM 驱动, 靠外部方波发声, 频率可调
 */
class BuzzerPassive : public BuzzerBase
{
public:
    explicit BuzzerPassive(GPTIMER_Regs *htim, DL_TIMER_CC_INDEX tim_channel)
        : htim_(htim), tim_channel_(tim_channel)
    {}

    BuzzerPassive() = delete;
    BuzzerPassive(const BuzzerPassive &) = delete;
    BuzzerPassive &operator=(const BuzzerPassive &) = delete;

    void Init() override;
    void On() override;
    void Off() override;

    /**
     * @brief 设置发声频率
     * @param freq_hz 频率(Hz), 超出范围会被限幅
     *
     * PSC 不动, 由频率反算 ARR(LOAD), 比较值取一半保证占空比恒 50%。
     */
    void SetFrequency(uint32_t freq_hz);

    // 当前配置的发声频率
    uint32_t GetFrequency() const;

    // 当前配置下能发出的最低/最高频率
    uint32_t GetMinFrequency() const;
    uint32_t GetMaxFrequency() const;

    // 覆盖计数时钟来源频率(Hz), 例如 ULP 域的定时器填 40000000
    void SetCounterClockHz(uint32_t hz) { base_clock_hz_ = hz; }

protected:
    // 上电后的默认发声频率, 一般无源蜂鸣器的谐振点在 2k ~ 4kHz
    uint32_t default_freq_ = 2000;

    // 占空比固定 50%
    static constexpr float kDutyPercent = 50.0f;

    // 16 位定时器 ARR 的上限
    static constexpr uint32_t kMaxArr = 0xFFFF;

    // 50% 占空比一个周期至少需要 2 个计数
    static constexpr uint32_t kMinPeriod = 2;

    GPTIMER_Regs *htim_;
    DL_TIMER_CC_INDEX tim_channel_;

    // 计数时钟的来源频率(未分频)
    uint32_t base_clock_hz_ = DRV_BUSCLK_HZ;

    // 定时器的计数时钟(Hz), 已经把分频和预分频算进去了
    uint32_t GetCounterClockHz() const;

    // 频率 <-> ARR 换算, 一个周期的计数 = ARR + 1
    uint32_t FreqToArr(uint32_t freq_hz) const;

    // 按当前 ARR 写比较值(发声 50%, 静音恒低)
    void UpdateCompare();
};

} // namespace drv

#endif // DRV_BUZZER_H
