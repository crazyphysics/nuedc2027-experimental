/**
 * @file    mod_indicators.h
 * @author  lyh
 * @date    2026-12-20
 * @brief   指示灯与提示音管理系统
 *
 * LED 分配:
 *   LED_BLE : 遥控链路在线常亮 / 离线熄灭
 *   LED_COMM: 系统状态, 正常常亮 / 校准慢闪 / 故障快闪
 *   LED_PWR_1/2/3: 电量三格, >=75% 全亮, >=50% 亮两格, >=10% 亮一格,
 *                  <10% 三格快闪
 *
 * 提示音默认按队列顺序播放; 可通过 SetSoundPreempt(true) 改为按优先级抢占,
 * 抢占时优先级: 故障 > 电机堵转 > 低电量 > 链路变化 > 开机音效。
 */
#ifndef MOD_INDICATORS_H
#define MOD_INDICATORS_H

#include <cstdint>

#include "dev_midi.h"
#include "drv_led.h"

namespace mod
{

class Indicators
{
public:
    enum class SystemState : uint8_t
    {
        kCalibrating = 0,   // 开机校准中, LED_COMM 慢闪
        kReady,             // 正常, LED_COMM 常亮
        kFault,             // 外设故障, LED_COMM 快闪
    };

    Indicators(drv::Led &comm_led, drv::Led &link_led,
               drv::Led &pwr1_led, drv::Led &pwr2_led, drv::Led &pwr3_led,
               dev::Midi &midi);

    Indicators() = delete;
    Indicators(const Indicators &) = delete;

    // 初始化显示与状态; 必须在 1 ms 定时回调开始前调用
    void Init();

    // 更新系统状态; 进入 kFault 时触发一次故障告警音
    void SetSystemState(SystemState state);

    // 更新遥控链路在线状态; 状态变化时触发提示音
    void SetLinkOnline(bool online);

    // 更新电池电量 0~100; 进入 <10% 时触发一次低电量提示音
    void SetBatteryLevel(uint8_t level);

    // 更新电机堵转/异常状态; 进入异常时触发一次提示音
    void SetMotorStalled(bool stalled);

    // 配置提示音是否抢占; false(默认)按队列顺序播放, true按优先级打断
    void SetSoundPreempt(bool enabled);

    // 播放开机成功/失败音效
    void PlayStartup(bool success);

    // 1 ms 定时回调: 推进 LED 闪烁与提示音状态
    void Timer1msCallback();

private:
    enum SoundPriority : uint8_t
    {
        kPriorityNone = 0,
        kPriorityStartup,
        kPriorityLink,
        kPriorityLowBattery,
        kPriorityMotorStall,
        kPriorityFault,
    };

    void PlaySound(SoundPriority priority, const dev::MusicNoteEvent *events,
                   uint8_t count);

    drv::Led &comm_led_;
    drv::Led &link_led_;
    drv::Led &pwr1_led_;
    drv::Led &pwr2_led_;
    drv::Led &pwr3_led_;
    dev::Midi &midi_;

    uint32_t ms_ = 0;                   // 1 ms 计数, 用于闪烁
    SystemState system_state_ = SystemState::kReady;
    bool link_online_ = false;
    bool battery_known_ = false;
    uint8_t battery_level_ = 0;
    bool low_battery_active_ = false;   // 已触发过低电量提示, 恢复后重新使能
    bool motor_stalled_ = false;        // 电机堵转提示是否已触发, 恢复后重新使能
    uint32_t stall_sound_last_ms_ = 0;  // 上次堵转提示音触发时间, ms
    bool sound_preempt_ = false;        // 提示音抢占模式, 默认关闭(队列播放)
    uint8_t sound_priority_ = kPriorityNone;  // 抢占模式下当前提示音优先级
    bool sound_started_ = false;        // 抢占模式下当前提示音是否已开始播放
};

} // namespace mod

#endif // MOD_INDICATORS_H
