/**
 * @file bridge_node.cpp
 * @brief 下位机串口桥接节点实现
 */
#include "mcu_serial_bridge/bridge_node.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>

namespace mcu_serial_bridge
{

namespace
{

// 协议原始整数单位 → 国际单位制 (mm/s → m/s, mm/s^2 → m/s^2, mrad/s → rad/s)
constexpr double kScaleSi = 1e-3;

// 串口打开失败后的重试间隔
constexpr std::chrono::milliseconds kOpenRetryPeriod{1000};

// 默认串口设备路径: 配置缺失或配置设备不存在时回退使用
constexpr const char* kDefaultPort = "/dev/ttyUSB0";

// 速度指令有效时长: 超过该时间未收到新 /cmd_vel 则下发 0 速度
constexpr std::chrono::milliseconds kCmdVelTimeout{500};

} // namespace

BridgeNode::BridgeNode()
: rclcpp::Node("mcu_serial_bridge")
{
    port_name_ = declare_parameter<std::string>("port", kDefaultPort);
    baud_rate_ = declare_parameter<int>("baud_rate", 115200);
    online_timeout_ =
        std::chrono::milliseconds(declare_parameter<int>("timeout_ms", 100));
    const double publish_rate_hz =
        declare_parameter<double>("publish_rate_hz", 100.0);
    const double offline_publish_rate_hz =
        declare_parameter<double>("offline_publish_rate_hz", 1.0);
    offline_publish_period_ = std::chrono::milliseconds(
        static_cast<int>(1000.0 / offline_publish_rate_hz));

    publisher_ = create_publisher<mcu_msgs::msg::McuState>(
        "mcu_state", rclcpp::QoS(10));

    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", rclcpp::QoS(10),
        [this](const geometry_msgs::msg::Twist::SharedPtr msg)
        {
            OnCmdVel(msg);
        });

    if (publish_rate_hz <= 0.0)
    {
        RCLCPP_ERROR(get_logger(), "publish_rate_hz 必须大于 0, 回退为 100 Hz");
        timer_ = create_wall_timer(std::chrono::milliseconds(10),
                                   [this]() { OnTimer(); });
    }
    else
    {
        const auto period = std::chrono::nanoseconds(
            static_cast<int64_t>(1e9 / publish_rate_hz));
        timer_ = create_wall_timer(period, [this]() { OnTimer(); });
    }

    RCLCPP_INFO(get_logger(), "串口桥接节点已启动: port=%s baud_rate=%d",
                port_name_.c_str(), baud_rate_);
}

void BridgeNode::OnTimer()
{
    const auto now = std::chrono::steady_clock::now();

    // 串口未打开时按重试间隔尝试打开
    if (!serial_.IsOpen())
    {
        if (!has_open_attempt_ || now - last_open_attempt_ >= kOpenRetryPeriod)
        {
            has_open_attempt_ = true;
            last_open_attempt_ = now;

            // 始终使用配置的串口设备, 不回退到其他设备
            if (serial_.Open(port_name_, baud_rate_))
            {
                parser_ = proto::StreamParser();
                RCLCPP_INFO(get_logger(), "已打开串口 %s", port_name_.c_str());
            }
            else if (serial_.LastError() == ENOENT)
            {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                     "找不到串口设备 %s, 稍后重试",
                                     port_name_.c_str());
            }
            else
            {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                     "打开串口 %s 失败: %s, 稍后重试",
                                     port_name_.c_str(),
                                     std::strerror(serial_.LastError()));
            }
        }
    }

    // 读取串口数据并解析所有可用帧
    if (serial_.IsOpen())
    {
        while (true)
        {
            const ssize_t n = serial_.Read(read_buffer_, sizeof(read_buffer_));
            if (n < 0)
            {
                RCLCPP_WARN(get_logger(), "读取串口 %s 失败: %s, 关闭并重连",
                            port_name_.c_str(),
                            std::strerror(serial_.LastError()));
                serial_.Close();
                break;
            }
            if (n == 0)
            {
                break;
            }
            parser_.Feed(
                read_buffer_, static_cast<size_t>(n),
                [this](uint8_t type, const uint8_t* payload, uint8_t length)
                {
                    OnFrame(type, payload, length);
                });
        }
    }

    // 串口打开期间持续下发控制指令, 指令过期或未收到过时下发 0 速度
    if (serial_.IsOpen())
    {
        const bool fresh =
            has_cmd_vel_ && (now - last_cmd_vel_time_ <= kCmdVelTimeout);
        SendControlCommand(fresh ? target_linear_ : 0.0,
                           fresh ? target_angular_ : 0.0);
    }

    // 在超时时间内收到过有效上行帧则判定为在线
    const bool online =
        has_frame_ && (now - last_frame_time_ <= online_timeout_);

    if (online)
    {
        // 离线 → 在线切换时提示恢复
        if (!online_)
        {
            RCLCPP_INFO(get_logger(), "下位机上线: 已收到合法上行帧");
        }
        online_ = true;
        has_offline_published_ = false;
        publisher_->publish(BuildMessage(true));
    }
    else
    {
        // 刚离开在线状态时清零缓存, 避免残留旧数据
        if (online_)
        {
            online_ = false;
            ClearCache();
            RCLCPP_WARN(get_logger(),
                        "下位机离线: 超过 %.0f ms 未收到合法上行帧",
                        static_cast<double>(online_timeout_.count()));
        }
        if (!has_offline_published_ ||
            now - last_offline_publish_ >= offline_publish_period_)
        {
            last_offline_publish_ = now;
            has_offline_published_ = true;
            publisher_->publish(BuildMessage(false));
        }
    }
}

void BridgeNode::OnFrame(uint8_t type, const uint8_t* payload, uint8_t length)
{
    switch (static_cast<proto::FrameType>(type))
    {
    case proto::FrameType::kMotionSensing:
    {
        proto::MotionSensing raw{};
        if (!proto::DeserializePayload(payload, length, &raw))
        {
            return;
        }
        motion_cache_.encoder_left_velocity =
            static_cast<double>(raw.encoder_left_velocity) * kScaleSi;
        motion_cache_.encoder_right_velocity =
            static_cast<double>(raw.encoder_right_velocity) * kScaleSi;
        motion_cache_.imu_accel_x =
            static_cast<double>(raw.imu_accel_x) * kScaleSi;
        motion_cache_.imu_accel_y =
            static_cast<double>(raw.imu_accel_y) * kScaleSi;
        motion_cache_.imu_accel_z =
            static_cast<double>(raw.imu_accel_z) * kScaleSi;
        motion_cache_.imu_gyro_x =
            static_cast<double>(raw.imu_gyro_x) * kScaleSi;
        motion_cache_.imu_gyro_y =
            static_cast<double>(raw.imu_gyro_y) * kScaleSi;
        motion_cache_.imu_gyro_z =
            static_cast<double>(raw.imu_gyro_z) * kScaleSi;
        last_frame_time_ = std::chrono::steady_clock::now();
        has_frame_ = true;
        break;
    }
    case proto::FrameType::kOperatingStatus:
    {
        proto::OperatingStatus raw{};
        if (!proto::DeserializePayload(payload, length, &raw))
        {
            return;
        }
        status_cache_.battery_level =
            static_cast<double>(raw.battery_level);
        status_cache_.track_status = raw.track_status;
        status_cache_.periph_status = raw.periph_status;
        status_cache_.running_status = raw.running_status;
        status_cache_.target_linear_velocity =
            static_cast<double>(raw.target_linear_velocity) * kScaleSi;
        status_cache_.target_angular_velocity =
            static_cast<double>(raw.target_angular_velocity) * kScaleSi;
        last_frame_time_ = std::chrono::steady_clock::now();
        has_frame_ = true;
        break;
    }
    default:
        // 其他帧类型当前不处理
        break;
    }
}

void BridgeNode::OnCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg)
{
    // 仅缓存最新指令, 实际发送由定时器周期完成
    target_linear_ = msg->linear.x;
    target_angular_ = msg->angular.z;
    last_cmd_vel_time_ = std::chrono::steady_clock::now();
    has_cmd_vel_ = true;
}

void BridgeNode::SendControlCommand(double linear_velocity,
                                    double angular_velocity)
{
    // 国际单位制 → 协议原始单位 (1 LSB = 1 mm/s 或 1 mrad/s), 四舍五入并限幅到 int16
    const double linear_raw = std::round(linear_velocity / kScaleSi);
    const double angular_raw = std::round(angular_velocity / kScaleSi);
    proto::ControlCommand cmd{};
    cmd.linear_velocity = static_cast<int16_t>(
        std::clamp(linear_raw, -32768.0, 32767.0));
    cmd.angular_velocity = static_cast<int16_t>(
        std::clamp(angular_raw, -32768.0, 32767.0));

    uint8_t wire[proto::kMaxWireSize];
    const size_t n = proto::SerializeFrame(
        proto::FrameType::kControlCommand, cmd, wire, sizeof(wire));
    if (n == 0)
    {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "ControlCommand 组帧失败");
        return;
    }
    if (!serial_.Write(wire, n))
    {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "发送 ControlCommand 失败: %s",
                             std::strerror(serial_.LastError()));
    }
}

mcu_msgs::msg::McuState BridgeNode::BuildMessage(bool online) const
{
    mcu_msgs::msg::McuState msg{};
    msg.online = online;
    if (online)
    {
        msg.motion = motion_cache_;
        msg.status = status_cache_;
    }
    return msg;
}

void BridgeNode::ClearCache()
{
    motion_cache_ = mcu_msgs::msg::MotionSensing{};
    status_cache_ = mcu_msgs::msg::OperatingStatus{};
}

} // namespace mcu_serial_bridge
