/**
 * @file    ita_robot.cpp
 * @author  lyh
 * @date    2026-11-29
 * @brief   整车整合实现
 */
#include "ita_robot.h"

#include "alg_math.h"
#include "bsp.h"
#include "drv_systick.h"

namespace
{
//

constexpr uint32_t kPowerOnDelay = 1000;

// SI 单位 -> 协议整数(千分之一), 并按 int16 限幅: m/s^2 -> mm/s^2, rad/s -> mrad/s
int16_t ToInt16Milli(float value)
{
    float scaled = value * 1000.0f;
    alg::MathClamp(scaled, -32767.0f, 32767.0f);
    return static_cast<int16_t>(scaled);
}

} // namespace

Robot::Robot(drv::Led &status_led)
    : mechanical_(),
      chassis_(motor_a, motor_b, encoder_e1, encoder_e2, mechanical_),
      bluetooth_(uart_ble),
      imu_(imu),
      midi_(buzzer),
      status_led_(status_led)
{
}

void Robot::Init()
{
    // 上电延时
    SysTick_DelayMs(kPowerOnDelay);

    // 机械参数使用 Chassis::Mechanical 的类内占位值
    alg::PidParameters pid{};
    pid.k_p = 0.0f;
    pid.k_i = 0.0f;
    pid.k_d = 0.0f;
    pid.out_max = 1.0f;
    pid.i_out_max = 1.0f;
    pid.d_first = true;

    chassis_.Init(pid);
    bluetooth_.Init();

    // 协议 int16 上限约 ±3.34 g / ±1877 dps, 量程取 ±4 g / ±1000 dps
    dev::ICM42670::Configuration imu_config{};
    imu_config.gyro_fs = dev::ICM42670::GyroFullScale::kDps1000;
    imu_config.accel_fs = dev::ICM42670::AccelFullScale::kG4;
    imu_config.odr = dev::ICM42670::OutputDataRate::kHz100;
    imu_.Init(imu_config);

    uart_comm_parser_ = proto::StreamParser{};

    // 开机自检
    // if(SeltTest())
    {
        inited_ = true;
    }
    
    // 开机音效
    midi_.Init(240);
    if (inited_)
    {
        midi_.AddEvents(music::g_music_success, music::kMusicSuccess);
    }
    else
    {
        midi_.AddEvents(music::g_music_fail, music::kMusicFail);
    }
    
}

void Robot::TaskLoop()
{
    // 阻塞读取 IMU, 8 MHz 下 15 字节约 15 us
    imu_.Read();
}

void Robot::UartCommRxCallback(uint8_t *data, uint16_t length)
{
    uart_comm_parser_.Feed(
        data, length,
        [](uint8_t type, const uint8_t *payload, uint8_t payload_length)
        {
            if (static_cast<proto::FrameType>(type) !=
                proto::FrameType::kLedTest)
            {
                return;
            }

            proto::LedTest led_test{};
            if (!proto::DeserializePayload(payload, payload_length, &led_test))
            {
                return;
            }

            if (led_test.led_mask & proto::kLedTestPwr1)
            {
                led_pwr_1.On();
            }
            else
            {
                led_pwr_1.Off();
            }
        });
}

void Robot::Tim1msCalculateCallback()
{
    midi_.Timer1msCalculateCallback();

    // // 放完一轮后重新塞入, 实现无限循环
    // if (midi_.GetStatus() == dev::Midi::Status::kIdle)
    // {
    //     midi_.AddEvents(music::g_music_dadongbei, music::kMusicDadongbei);
    // }
}

void Robot::TimCalculatePeriodElapsedCallback(float dt_s)
{
    bluetooth_.TimerAliveCallback(dt_s);

    if (!bluetooth_.IsOnline())
    {
        // 失联: 目标清零
        chassis_.SetTarget(0.0f, 0.0f);
        status_led_.Off();
    }
    else
    {
        status_led_.On();
        const proto::ControlCommand command = bluetooth_.GetControlCommand();
        chassis_.SetTarget(command.linear_velocity / 1000.0f,
                           command.angular_velocity / 1000.0f);
    }

    chassis_.TimerUpdateCallback(dt_s);

    // KEY1 按下(接地): 覆盖速度环输出, PB0/PB1 固定 50% 占空比 (TIMA1 1 kHz)
    if (key1.IsPressed())
    {
        motor_a.SetDuty(0.5f);
        motor_b.SetDuty(0.5f);
        motor_a.TimerUpdateCallback();
        motor_b.TimerUpdateCallback();
    }

    // 10 ms 回调 2 分频 = 20 ms, 50Hz 上报
    if (++status_divider_ >= 2)
    {
        status_divider_ = 0;
        SendMotionSensing();
    }
}

void Robot::SendMotionSensing()
{
    dev::ICM42670::Data sample;
    if (imu_.GetData(sample))   // 取最新一帧, 没有新数据就沿用上次
    {
        imu_sample_ = sample;
    }

    proto::MotionSensing motion{};
    motion.encoder_left_velocity = 0;   // 本次不报编码器
    motion.encoder_right_velocity = 0;
    motion.imu_accel_x = ToInt16Milli(imu_sample_.ax);
    motion.imu_accel_y = ToInt16Milli(imu_sample_.ay);
    motion.imu_accel_z = ToInt16Milli(imu_sample_.az);
    motion.imu_gyro_x = ToInt16Milli(imu_sample_.gx);
    motion.imu_gyro_y = ToInt16Milli(imu_sample_.gy);
    motion.imu_gyro_z = ToInt16Milli(imu_sample_.gz);

    bluetooth_.SendMotionSensing(motion);
}

void Robot::SendOperatingStatus()
{
    proto::OperatingStatus status{};
    status.battery_level = 0;   // 无电量采样
    status.track_status = 0;    // 未实现循迹
    status.running_status = 0;  // 语义未定义
    status.periph_status = bluetooth_.IsOnline() ? proto::kPeriphCommSpp : 0;

    const mod::ChassisVelocity &target = chassis_.GetTargetVelocity();
    status.target_linear_velocity =
        static_cast<int16_t>(target.linear * 1000.0f);   // m/s -> mm/s
    status.target_angular_velocity =
        static_cast<int16_t>(target.angular * 1000.0f);  // rad/s -> mrad/s

    bluetooth_.SendOperatingStatus(status);
}

void Robot::Tim100msAlivePeriodElapsedCallback()
{
    // 预留: 电机/链路 100 ms 掉线检测
}

void Robot::Tim1000msAlivePeriodElapsedCallback()
{
    // 预留: 上位机 1 s 存活窗口
}
