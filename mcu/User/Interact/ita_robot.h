/**
 * @file    ita_robot.h
 * @author  lyh
 * @date    2026-11-29
 * @brief   整车整合: 底盘、蓝牙链路与串口交互
 */
#ifndef ITA_ROBOT_H
#define ITA_ROBOT_H

#include <cstdint>

#include "dev_icm42670.h"
#include "dev_midi.h"
#include "drv_led.h"
#include "mod_bluetooth.h"
#include "mod_chassis.h"
#include "protocol.h"

class Robot
{
public:
    explicit Robot(drv::Led &status_led);

    Robot() = delete;
    Robot &operator=(const Robot &) = delete;

    // 初始化底盘与蓝牙; 必须在 BspInit() 之后调用
    void Init();

    // UART_COMM 接收回调, 由 Task 转发
    void UartCommRxCallback(uint8_t *data, uint16_t length);

    // 1 ms 定时回调: 推进 MIDI 播放器; 必须在 1 ms 中断里调用
    void Tim1msCalculateCallback();

    // 10 ms 控制回调, dt_s 单位秒
    void TimCalculatePeriodElapsedCallback(float dt_s);

    // 主循环回调: 阻塞读取 IMU
    void TaskLoop();

    // 预留周期回调
    void Tim100msAlivePeriodElapsedCallback();
    void Tim1000msAlivePeriodElapsedCallback();

private:
    // 组装并上报一帧 OperatingStatus
    void SendOperatingStatus();

    // 组装并上报一帧 MotionSensing(IMU 实值, 编码器填 0)
    void SendMotionSensing();

    mod::Chassis::Mechanical mechanical_;
    mod::Chassis chassis_;
    mod::Bluetooth bluetooth_;
    dev::ICM42670 &imu_;
    dev::ICM42670::Data imu_sample_{};   // 最近一帧 IMU 数据
    dev::Midi midi_;                     // 无源蜂鸣器 MIDI 播放器
    drv::Led &status_led_;
    proto::StreamParser uart_comm_parser_{};
    uint8_t status_divider_ = 0;   // 10 ms 回调 2 分频, 50Hz 上报

    // 初始化完成标志
    bool inited_ = false;
};

#endif // ITA_ROBOT_H
