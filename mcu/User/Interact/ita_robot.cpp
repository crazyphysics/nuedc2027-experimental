/**
 * @file    ita_robot.cpp
 * @author  lyh
 * @date    2026-11-29
 * @brief   整车整合实现
 */
#include "ita_robot.h"

#include <cstdio>

#include "bsp.h"
#include "drv_irq.h"
#include "drv_systick.h"

// 调试模式底盘变量(mod_chassis.cpp 中的 extern "C" 符号)
extern "C"
{
extern volatile uint8_t chassis_dbg_enable;
extern volatile float chassis_dbg_target_left;
extern volatile float chassis_dbg_target_right;
extern volatile float chassis_dbg_kp;
extern volatile float chassis_dbg_ki;
extern volatile float chassis_dbg_kd;
extern volatile float chassis_dbg_dead_zone;
extern volatile float chassis_dbg_out_max;
extern volatile float chassis_dbg_i_out_max;
extern volatile float chassis_dbg_now_left;
extern volatile float chassis_dbg_now_right;
extern volatile float chassis_dbg_out_left;
extern volatile float chassis_dbg_out_right;
}

namespace
{
//

constexpr uint32_t kPowerOnDelay = 1000;

// 电池电量低于该百分比时认为电机异常, 拒绝速度目标
constexpr uint8_t kBatteryLowLevel = 10;

// 底盘模式: 调 PID 时改为 mod::Chassis::Mode::kDebug
constexpr mod::Chassis::Mode kChassisMode = mod::Chassis::Mode::kNormal;

// 遥控来源: kCrsf 使用 UART_BLE 上的 CRSF 接收机; kMiniPc 使用 UART3(USB 串口) 的 MiniPC 协议
// 注意: kDebug 模式下 UART3 被调试命令行占用, 此时不会初始化 MiniPC
constexpr Robot::RemoteSource kRemoteSource = Robot::RemoteSource::kMiniPc;

/**
 * @brief 从字符串解析一个可选带符号的十进制浮点数
 * @param p 输入字符串指针, 成功后前移到数字末尾
 * @param out 解析结果
 * @return true 解析成功
 */
bool ParseFloat(const char *&p, float &out)
{
    while (*p == ' ' || *p == '\t')
    {
        ++p;
    }

    bool negative = false;
    if (*p == '+' || *p == '-')
    {
        negative = (*p == '-');
        ++p;
    }

    bool has_digit = false;
    float integer_part = 0.0f;
    while (*p >= '0' && *p <= '9')
    {
        integer_part = integer_part * 10.0f + static_cast<float>(*p - '0');
        has_digit = true;
        ++p;
    }

    float fraction_part = 0.0f;
    float scale = 0.1f;
    if (*p == '.')
    {
        ++p;
        while (*p >= '0' && *p <= '9')
        {
            fraction_part += static_cast<float>(*p - '0') * scale;
            scale *= 0.1f;
            has_digit = true;
            ++p;
        }
    }

    if (!has_digit)
    {
        return false;
    }

    out = negative ? -(integer_part + fraction_part) : (integer_part + fraction_part);
    return true;
}

/**
 * @brief 浮点数量化为千分之一整数, 供遥测文本输出
 */
int32_t ToMilli(float value)
{
    return (value >= 0.0f) ? static_cast<int32_t>(value * 1000.0f + 0.5f)
                           : static_cast<int32_t>(value * 1000.0f - 0.5f);
}


} // namespace

Robot *Robot::instance_ = nullptr;

Robot::Robot()
    : mechanical_(),
      chassis_(motor_a, motor_b, encoder_e1, encoder_e2, mechanical_),
      crsf_(uart_ble),
      minipc_(uart3),
      imu_module_(imu),
      midi_(buzzer),
      indicators_(led_comm, led_ble, led_pwr_3, led_pwr_2, led_pwr_1, midi_)
{
    instance_ = this;
}

void Robot::Init()
{
    // 1 ms 定时处理先就绪, 使上电校准期间 LED_COMM 慢闪可见
    midi_.Init(240);
    indicators_.Init();
    started_ = true;
    indicators_.SetSystemState(mod::Indicators::SystemState::kCalibrating);

    // 上电延时
    SysTick_DelayMs(kPowerOnDelay);

    // 机械参数使用 Chassis::Mechanical 的类内占位值
    // 速度环 PID: 2026-12-19 在 debug 模式实测调参 (目标 ±150~±450 rad/s)
    // 输出量纲 ±32767 对应满占空比 ±1.0 (原 0.001/0.004/1.0/0.4 ×32767)
    alg::PidParameters pid{};
    pid.k_p = 20.0f;
    pid.k_i = 400.0f;
    pid.k_d = 0.0f;
    pid.out_max = dev::MotorSpeedController::kPidOutputFullScale;
    pid.i_out_max = pid.out_max / 2;
    pid.d_first = true;

    chassis_.Init(pid, kChassisMode);
    battery_.Init();

    if (kRemoteSource == Robot::RemoteSource::kCrsf)
    {
        crsf_.Init();
    }
    else if (kChassisMode != mod::Chassis::Mode::kDebug)
    {
        // kDebug 时 UART3 留给调试命令行, 不初始化 MiniPC
        minipc_.Init();
    }

    // 量程取 ±4 g / ±1000 dps
    dev::ICM42670::Configuration imu_config{};
    imu_config.gyro_fs = dev::ICM42670::GyroFullScale::kDps1000;
    imu_config.accel_fs = dev::ICM42670::AccelFullScale::kG4;
    imu_config.odr = dev::ICM42670::OutputDataRate::kHz100;
    // 包含设备初始化与上电陀螺仪零偏校准, 期间需保持静止
    bool self_test_ok = imu_module_.Init(imu_config);
    // EEPROM 总 MAGIC 已在 BspInit() 中自检
    self_test_ok = self_test_ok && eeprom.IsMagicValid();

    uart_comm_parser_ = proto::StreamParser{};

    if (kChassisMode == mod::Chassis::Mode::kDebug)
    {
        DebugCliInit();
    }

    inited_ = true;

    // 自检结果映射到系统状态与开机音效
    indicators_.SetSystemState(
        self_test_ok ? mod::Indicators::SystemState::kReady
                     : mod::Indicators::SystemState::kFault);
    indicators_.PlayStartup(self_test_ok);
}

void Robot::TaskLoop()
{
    // 轮询 UART3 DMA 已接收的数据
    minipc_.TaskLoop();

    const uint32_t now_ms = static_cast<uint32_t>(SysTick_GetCurrentTimeMs());

    // IMU 业务层负责按 100 Hz 读取设备并更新校准/滤波结果
    if (imu_module_.TaskLoop())
    {
        drv::IrqGuard guard;
        imu_sample_ = imu_module_.GetData();
    }

    // 电池每 100 ms 采样一次, ADC 阻塞时间很短
    if (static_cast<uint32_t>(now_ms - battery_last_ms_) >= 100u)
    {
        battery_last_ms_ = now_ms;
        battery_.Read();
        battery_level_ = battery_.GetLevel();
        battery_valid_ = true;
    }

    if (kChassisMode == mod::Chassis::Mode::kDebug)
    {
        DebugCliPoll();
    }
}

void Robot::DebugCliInit()
{
    debug_line_len_ = 0;
    debug_line_ready_ = false;
    debug_telem_period_ms_ = 0;
    debug_telem_last_ms_ = 0;

    uart3.Init(drv::Uart::Mode::Interrupt, drv::Uart::Mode::Interrupt);
    uart3.SetRxCallback(OnDebugUartRx);
    uart3.SetRxModeInterrupt(1);
}

/**
 * @brief UART3 调试命令行接收回调: 拼出一行后置位, 未消费前丢弃后续字节
 */
void Robot::OnDebugUartRx(uint8_t *data, uint16_t length)
{
    Robot *self = instance_;
    if (self == nullptr || self->debug_line_ready_)
    {
        return;
    }

    for (uint16_t i = 0; i < length; ++i)
    {
        const char c = static_cast<char>(data[i]);
        if (c == '\r' || c == '\n')
        {
            if (self->debug_line_len_ > 0)
            {
                self->debug_line_[self->debug_line_len_] = '\0';
                self->debug_line_ready_ = true;
            }
            continue;
        }

        if (self->debug_line_len_ < (sizeof(self->debug_line_) - 1))
        {
            self->debug_line_[self->debug_line_len_++] = c;
        }
    }
}

void Robot::DebugCliPoll()
{
    if (debug_line_ready_)
    {
        DebugHandleLine(debug_line_);
        debug_line_len_ = 0;
        debug_line_ready_ = false;
    }

    if (debug_telem_period_ms_ > 0u)
    {
        const uint32_t now_ms = static_cast<uint32_t>(SysTick_GetCurrentTimeMs());
        if (static_cast<uint32_t>(now_ms - debug_telem_last_ms_) >= debug_telem_period_ms_)
        {
            debug_telem_last_ms_ = now_ms;
            DebugSendTelemetry();
        }
    }
}

void Robot::DebugHandleLine(const char *line)
{
    const char *p = line;
    while (*p == ' ' || *p == '\t')
    {
        ++p;
    }
    if (*p == '\0')
    {
        return;
    }

    const char command = *p++;
    float a = 0.0f;
    float b = 0.0f;
    float c = 0.0f;

    switch (command)
    {
    case 'T':
        if (ParseFloat(p, a) && ParseFloat(p, b))
        {
            chassis_dbg_target_left = a;
            chassis_dbg_target_right = b;
        }
        break;

    case 'P':
        if (ParseFloat(p, a) && ParseFloat(p, b) && ParseFloat(p, c))
        {
            chassis_dbg_kp = a;
            chassis_dbg_ki = b;
            chassis_dbg_kd = c;
        }
        break;

    case 'D':
        if (ParseFloat(p, a))
        {
            chassis_dbg_dead_zone = a;
        }
        break;

    case 'L':
        if (ParseFloat(p, a) && ParseFloat(p, b))
        {
            chassis_dbg_out_max = a;
            chassis_dbg_i_out_max = b;
        }
        break;

    case 'E':
        if (ParseFloat(p, a))
        {
            if (a != 0.0f)
            {
                chassis_dbg_enable = 1u;
            }
            else
            {
                chassis_dbg_target_left = 0.0f;
                chassis_dbg_target_right = 0.0f;
                chassis_dbg_enable = 0u;
            }
        }
        break;

    case 'S':
        if (ParseFloat(p, a))
        {
            debug_telem_period_ms_ = (a > 0.0f) ? static_cast<uint32_t>(a) : 0u;
            debug_telem_last_ms_ = static_cast<uint32_t>(SysTick_GetCurrentTimeMs());
        }
        break;

    case 'Q':
        DebugSendTelemetry();
        break;

    case 'Z':
        chassis_dbg_target_left = 0.0f;
        chassis_dbg_target_right = 0.0f;
        chassis_dbg_enable = 0u;
        break;

    default:
        break;
    }
}

void Robot::DebugSendTelemetry()
{
    char buffer[80];
    const int length = snprintf(
        buffer, sizeof(buffer), "D %ld %ld %ld %ld\r\n",
        static_cast<long>(ToMilli(chassis_dbg_now_left)),
        static_cast<long>(ToMilli(chassis_dbg_now_right)),
        static_cast<long>(ToMilli(chassis_dbg_out_left)),
        static_cast<long>(ToMilli(chassis_dbg_out_right)));

    if (length > 0 && length < static_cast<int>(sizeof(buffer)))
    {
        uart3.TransmitAdd(reinterpret_cast<const uint8_t *>(buffer),
                          static_cast<uint16_t>(length));
    }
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
    if (!started_)
    {
        return;
    }

    midi_.Timer1msCalculateCallback();
    indicators_.Timer1msCallback();
}

void Robot::TimCalculatePeriodElapsedCallback(float dt_s)
{
    if (!inited_)
    {
        return;
    }

    float linear_command = 0.0f;
    float angular_command = 0.0f;
    bool online = false;

    if (kRemoteSource == Robot::RemoteSource::kCrsf)
    {
        // 每 200 ms 做一次 CRSF 链路存活检查
        if (++crsf_alive_divider_ >= 20)
        {
            crsf_alive_divider_ = 0;
            crsf_.TimerAliveCallback();
        }

        const dev::Crsf::Data data = crsf_.GetData();
        online = (crsf_.GetStatus() == dev::Crsf::Status::kEnabled) &&
                 !data.failsafe;
        if (online)
        {
            // 右摇杆 Y(-1~+1) -> 线速度, 右摇杆 X(-1~+1) -> 角速度
            linear_command = data.right_y;
            angular_command = data.right_x;
        }
    }
    else
    {
        // MiniPC: 每 10 ms 喂狗检查, 500 ms 无有效控制帧判离线
        minipc_.TimerAliveCallback(dt_s);
        online = minipc_.IsOnline();
        if (online)
        {
            const proto::ControlCommand command = minipc_.GetControlCommand();
            const mod::Chassis::Limit &limit = chassis_.GetLimit();
            // 协议直接使用国际单位制 m/s、rad/s -> 归一化到 Limit
            linear_command = (limit.max_linear_velocity > 0.0f)
                                 ? command.linear_velocity / limit.max_linear_velocity
                                 : 0.0f;
            angular_command = (limit.max_angular_velocity > 0.0f)
                                  ? command.angular_velocity / limit.max_angular_velocity
                                  : 0.0f;
        }
    }

    indicators_.SetLinkOnline(online);
    if (battery_valid_)
    {
        indicators_.SetBatteryLevel(battery_level_);
    }
    const bool fault = !imu_module_.IsCalibrated() || !imu_module_.IsDeviceOk() ||
                       !eeprom.IsMagicValid();
    indicators_.SetSystemState(
        fault ? mod::Indicators::SystemState::kFault
              : mod::Indicators::SystemState::kReady);
    indicators_.SetMotorStalled(chassis_.IsLeftStalled() ||
                                chassis_.IsRightStalled());

    if (!online)
    {
        // 失联: 目标清零
        chassis_.SetTarget(0.0f, 0.0f);
    }
    else
    {
        if (battery_level_ < kBatteryLowLevel)
        {
            // 低电量: 拒绝速度目标, 目标清零
            chassis_.SetTarget(0.0f, 0.0f);
        }
        else
        {
            chassis_.SetTarget(linear_command, angular_command);
        }
    }

    chassis_.TimerUpdateCallback(dt_s);

    // KEY1 按下(接地): 覆盖速度环输出, 电机 A/B 固定 50% 占空比
    if (key1.IsPressed())
    {
        motor_a.SetDuty(0.5f);
        motor_b.SetDuty(0.5f);
        motor_a.TimerUpdateCallback();
        motor_b.TimerUpdateCallback();
    }

    // MiniPC 模式(非调试)下每 10 ms 上报一组遥测, 即 100Hz
    if (kRemoteSource == Robot::RemoteSource::kMiniPc &&
        kChassisMode != mod::Chassis::Mode::kDebug && inited_)
    {
        SendTelemetry();
    }
}

void Robot::SendTelemetry()
{
    proto::MotionSensing motion{};
    motion.encoder_left_velocity = chassis_.GetLeftWheelVelocity();
    motion.encoder_right_velocity = chassis_.GetRightWheelVelocity();
    motion.imu_accel_x = imu_sample_.ax;
    motion.imu_accel_y = imu_sample_.ay;
    motion.imu_accel_z = imu_sample_.az;
    motion.imu_gyro_x = imu_sample_.gx;
    motion.imu_gyro_y = imu_sample_.gy;
    motion.imu_gyro_z = imu_sample_.gz;

    proto::OperatingStatus status{};
    status.battery_level = battery_level_;
    status.track_status = 0;    // 未实现循迹
    status.running_status = 0;  // 语义未定义

    // 外设状态: IMU 按最近一次读写状态, 电机在电量正常时认为正常, UART3/MiniPC 为当前通信口
    status.periph_status = proto::kPeriphComm0;
    if (battery_level_ >= kBatteryLowLevel)
    {
        if (!chassis_.IsLeftStalled())
        {
            status.periph_status |= proto::kPeriphMotorLeft;
        }
        if (!chassis_.IsRightStalled())
        {
            status.periph_status |= proto::kPeriphMotorRight;
        }
    }
    if (imu_module_.IsDeviceOk())
    {
        status.periph_status |= proto::kPeriphImu;
    }
    if (eeprom.IsMagicValid())
    {
        status.periph_status |= proto::kPeriphEeprom;
    }

    const mod::ChassisVelocity &target = chassis_.GetTargetVelocity();
    status.target_linear_velocity = target.linear;
    status.target_angular_velocity = target.angular;

    minipc_.SendTelemetry(motion, status);
}

void Robot::Tim100msAlivePeriodElapsedCallback()
{
    // 预留: 电机/链路 100 ms 掉线检测
}

void Robot::Tim1000msAlivePeriodElapsedCallback()
{
    // 预留: 上位机 1 s 存活窗口
}
