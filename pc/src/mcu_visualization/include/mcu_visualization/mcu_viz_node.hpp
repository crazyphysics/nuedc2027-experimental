/**
 * @file mcu_viz_node.hpp
 * @brief 下位机状态 RViz 可视化辅助节点 (纯显示, 不做定位)
 *
 * 位姿/odom/TF 由 mcu_main_control 统一发布, 本节点只订阅 /mcu_state 发布:
 * - /mcu/imu (sensor_msgs/Imu)
 * - /joint_states (sensor_msgs/JointState) 左右轮转角, 驱动 URDF 轮子转动
 * - /mcu/viz/markers (visualization_msgs/MarkerArray) 实际/目标速度箭头
 */
#ifndef MCU_VISUALIZATION_MCU_VIZ_NODE_HPP
#define MCU_VISUALIZATION_MCU_VIZ_NODE_HPP

#include <chrono>

#include <rclcpp/rclcpp.hpp>

#include "mcu_msgs/msg/mcu_state.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace mcu_visualization
{

/**
 * @brief 下位机状态可视化辅助节点
 */
class McuVizNode : public rclcpp::Node
{
public:
    /**
     * @brief 构造节点, 声明参数, 创建发布者/订阅者
     */
    McuVizNode();

private:
    /**
     * @brief /mcu_state 回调: 积分轮子转角并发布显示用话题
     * @param msg 下位机总状态
     */
    void OnMcuState(const mcu_msgs::msg::McuState::SharedPtr msg);

    /**
     * @brief 发布 IMU 消息 (不含姿态)
     * @param msg   下位机状态
     * @param stamp 时间戳
     */
    void PublishImu(const mcu_msgs::msg::McuState& msg, const rclcpp::Time& stamp);

    /**
     * @brief 发布左右轮 joint_states
     * @param msg   下位机状态
     * @param stamp 时间戳
     */
    void PublishJointStates(const mcu_msgs::msg::McuState& msg,
                            const rclcpp::Time& stamp);

    /**
     * @brief 发布实际/目标速度箭头; online 为 false 时隐藏箭头
     * @param msg    下位机状态
     * @param online 是否在线
     * @param stamp  时间戳
     */
    void PublishMarkers(const mcu_msgs::msg::McuState& msg, bool online,
                        const rclcpp::Time& stamp);

    // 状态话题订阅者
    rclcpp::Subscription<mcu_msgs::msg::McuState>::SharedPtr
        state_subscription_;
    // 可视化话题发布者
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr
        joint_state_publisher_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
        marker_publisher_;

    // 轮半径, m (来自参数, 与 URDF 一致)
    double wheel_radius_ = 0.03;
    // 速度箭头显示比例, s (箭头长度 = 速度 * 比例)
    double arrow_scale_ = 0.5;

    // 上一次有效积分时刻
    std::chrono::steady_clock::time_point last_update_time_{};
    // 是否已开始积分 (离线后复位, 重新上线从 dt=0 开始)
    bool has_last_update_ = false;
    // 左右轮累计转角, rad
    double left_wheel_angle_ = 0.0;
    double right_wheel_angle_ = 0.0;
};

} // namespace mcu_visualization

#endif // MCU_VISUALIZATION_MCU_VIZ_NODE_HPP
