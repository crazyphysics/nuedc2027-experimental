/**
 * @file    ita_robot.h
 * @author  lyh
 * @date    2026-11-29
 * @brief   整车整合: 底盘、CRSF 遥控链路与串口交互
 */
#ifndef ITA_ROBOT_H
#define ITA_ROBOT_H

#include <cstdint>

#include "dev_battery.h"
#include "dev_crsf.h"
#include "dev_icm42670.h"
#include "dev_midi.h"
#include "drv_led.h"
#include "mod_chassis.h"
#include "mod_imu.h"
#include "mod_indicators.h"
#include "mod_minipc.h"
#include "protocol.h"

class Robot
{
public:
    Robot();
    Robot(const Robot &) = delete;
    Robot &operator=(const Robot &) = delete;

    // 遥控来源策略
    enum class RemoteSource : uint8_t
    {
        kCrsf = 0,  // UART_BLE(420000) 上的 CRSF 接收机
        kMiniPc,    // UART3(USB 串口, 115200) 上的 MiniPC 协议控制
    };

    // 初始化底盘与遥控链路(来源由 ita_robot.cpp 的 kRemoteSource 选择); 必须在 BspInit() 之后调用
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
    // 调试模式 UART3(115200 8N1) 命令行:
    //   E 1 / E 0         使能 / 停止 PID 输出(停止会复位积分并滑行)
    //   P kp ki kd        设置 PID 参数
    //   D dead_zone       设置误差死区 rad/s
    //   L out_max i_out_max 设置输出 / 积分限幅(±32767 对应满占空比)
    //   T left right      设置左右电机目标角速度 rad/s(前进为正)
    //   S ms              遥测周期 ms, 0 关闭
    //   Q                 立即回报一次
    //   Z                 停止并清零目标
    // 遥测行: D <now_l_mrad> <now_r_mrad> <out_l_milli> <out_r_milli>
    void DebugCliInit();
    void DebugCliPoll();
    void DebugHandleLine(const char *line);
    void DebugSendTelemetry();
    static void OnDebugUartRx(uint8_t *data, uint16_t length);

    // 组装并上报一组 100Hz 遥测: MotionSensing + OperatingStatus
    void SendTelemetry();

    static Robot *instance_;

    char debug_line_[96] = {};          // ISR 拼行缓冲
    uint8_t debug_line_len_ = 0;
    volatile bool debug_line_ready_ = false;
    uint32_t debug_telem_period_ms_ = 0; // 遥测周期, 0=关闭
    uint32_t debug_telem_last_ms_ = 0;

    mod::Chassis::Mechanical mechanical_;
    mod::Chassis chassis_;
    dev::Crsf crsf_;                     // UART_BLE 上的 CRSF 接收机
    mod::Minipc minipc_;                 // UART3(USB 串口) 上的 MiniPC 链路
    mod::Imu imu_module_;                // IMU 零偏校准与滤波业务层
    dev::ICM42670::Data imu_sample_{};   // 最近一帧处理后的 IMU 数据, 主循环写入, 定时中断读取
    dev::Battery battery_;               // 电池电压采样
    uint8_t battery_level_ = 0;          // 最近一次电量百分比, 主循环写入, 定时中断读取
    uint32_t battery_last_ms_ = 0;       // 上次电池采样时间, ms
    dev::Midi midi_;                     // 无源蜂鸣器 MIDI 播放器
    mod::Indicators indicators_;         // LED 与提示音管理系统
    proto::StreamParser uart_comm_parser_{};
    uint8_t crsf_alive_divider_ = 0;   // 10 ms 回调 5 分频, 50 ms 链路检查

    bool started_ = false;               // 1 ms 定时处理是否已启动
    bool inited_ = false;                // 初始化是否完成, 控制回调是否可运行
    bool battery_valid_ = false;         // 是否已获得首次电池采样
};

#endif // ITA_ROBOT_H
