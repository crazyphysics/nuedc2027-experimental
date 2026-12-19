/**
 * @file bridge_node.hpp
 * @brief 下位机串口桥接节点: 读取 ttyUSB、解析协议并发布 /mcu_state
 */
#ifndef MCU_SERIAL_BRIDGE_BRIDGE_NODE_HPP
#define MCU_SERIAL_BRIDGE_BRIDGE_NODE_HPP

#include <chrono>
#include <cstdint>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include "geometry_msgs/msg/twist.hpp"
#include "mcu_msgs/msg/mcu_state.hpp"
#include "mcu_serial_bridge/serial_port.hpp"
#include "protocol.h"

namespace mcu_serial_bridge
{

/**
 * @brief 串口桥接节点
 *
 * 周期性非阻塞读取串口, 用 proto::StreamParser 拆分上行帧。
 * 下位机在线(在超时时间内收到有效上行帧)时以 100 Hz 发布 /mcu_state,
 * 离线时以 1 Hz 发布 online=false 且其余字段清零的消息。
 */
class BridgeNode : public rclcpp::Node
{
public:
    /**
     * @brief 构造节点, 声明参数并创建发布者与定时器
     */
    BridgeNode();

private:
    /**
     * @brief 周期回调: 读取串口、解析帧并按在线状态发布话题
     */
    void OnTimer();

    /**
     * @brief 处理解析器回调给出的单帧
     * @param type    帧类型, 取值同 proto::FrameType
     * @param payload 载荷字节, 仅在本回调内有效
     * @param length  载荷字节数
     */
    void OnFrame(uint8_t type, const uint8_t* payload, uint8_t length);

    /**
     * @brief 填充在线状态消息: 下位机在线时填入缓存数据, 离线时清零
     * @param online 是否在线
     * @return 待发布的总状态消息
     */
    mcu_msgs::msg::McuState BuildMessage(bool online) const;

    /**
     * @brief /cmd_vel 回调: 缓存最新速度指令, 由定时器周期下发
     * @param msg 速度指令 (linear.x: m/s, angular.z: rad/s)
     */
    void OnCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg);

    /**
     * @brief 将速度指令换算为协议 ControlCommand 并串口下发
     * @param linear_velocity  目标线速度, m/s
     * @param angular_velocity 目标角速度, rad/s
     */
    void SendControlCommand(double linear_velocity, double angular_velocity);

    /**
     * @brief 清零运动与状态缓存
     */
    void ClearCache();

    // 串口对象
    SerialPort serial_;
    // 串口设备路径参数
    std::string port_name_;
    // 波特率参数
    int baud_rate_ = 115200;
    // 在线超时时间: 超过该时长无有效上行帧判定离线
    std::chrono::milliseconds online_timeout_{100};
    // 离线时发布间隔
    std::chrono::milliseconds offline_publish_period_{1000};

    // 总状态话题发布者
    rclcpp::Publisher<mcu_msgs::msg::McuState>::SharedPtr publisher_;
    // 速度指令话题订阅者
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
    // 驱动串口读写的定时器
    rclcpp::TimerBase::SharedPtr timer_;

    // 协议字节流解析器, 只在本节点单线程内使用
    proto::StreamParser parser_;
    // 串口原始读取缓冲
    uint8_t read_buffer_[512]{};

    // 最近一次收到有效上行帧的时刻
    std::chrono::steady_clock::time_point last_frame_time_{};
    // 是否曾收到过有效上行帧
    bool has_frame_ = false;
    // 当前是否判定为在线
    bool online_ = false;
    // 最近一次尝试打开串口的时刻
    std::chrono::steady_clock::time_point last_open_attempt_{};
    // 是否已尝试过打开串口
    bool has_open_attempt_ = false;
    // 最近一次发布离线消息的时刻
    std::chrono::steady_clock::time_point last_offline_publish_{};
    // 是否已发布过离线消息
    bool has_offline_published_ = false;

    // 缓存的运动传感数据 (SI 单位)
    mcu_msgs::msg::MotionSensing motion_cache_{};
    // 缓存的运行状态数据 (SI 单位)
    mcu_msgs::msg::OperatingStatus status_cache_{};

    // 最近一次收到的目标线速度, m/s
    double target_linear_ = 0.0;
    // 最近一次收到的目标角速度, rad/s
    double target_angular_ = 0.0;
    // 最近一次收到 /cmd_vel 的时刻
    std::chrono::steady_clock::time_point last_cmd_vel_time_{};
    // 是否收到过 /cmd_vel
    bool has_cmd_vel_ = false;
};

} // namespace mcu_serial_bridge

#endif // MCU_SERIAL_BRIDGE_BRIDGE_NODE_HPP
