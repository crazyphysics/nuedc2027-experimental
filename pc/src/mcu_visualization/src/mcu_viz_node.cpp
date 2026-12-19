/**
 * @file mcu_viz_node.cpp
 * @brief 下位机状态 RViz 可视化辅助节点实现
 */
#include "mcu_visualization/mcu_viz_node.hpp"

#include <std_msgs/msg/color_rgba.hpp>

namespace mcu_visualization
{

namespace
{

// 左右轮关节名 (与 URDF 保持一致)
constexpr const char* kLeftWheelJoint = "left_wheel_joint";
constexpr const char* kRightWheelJoint = "right_wheel_joint";
// IMU 坐标系名 (与 URDF 保持一致)
constexpr const char* kImuFrame = "imu_link";

// 单步积分时间上限, s: 防止消息中断后一次积分跳变过大
constexpr double kMaxIntegrateDt = 0.2;

} // namespace

McuVizNode::McuVizNode()
: rclcpp::Node("mcu_viz_node")
{
    wheel_radius_ = declare_parameter<double>("wheel_radius", 0.03);
    arrow_scale_ = declare_parameter<double>("arrow_scale", 0.5);

    state_subscription_ = create_subscription<mcu_msgs::msg::McuState>(
        "/mcu_state", rclcpp::QoS(10),
        [this](const mcu_msgs::msg::McuState::SharedPtr msg)
        {
            OnMcuState(msg);
        });
    imu_publisher_ =
        create_publisher<sensor_msgs::msg::Imu>("/mcu/imu", 10);
    joint_state_publisher_ =
        create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
    marker_publisher_ = create_publisher<visualization_msgs::msg::MarkerArray>(
        "/mcu/viz/markers", 10);

    RCLCPP_INFO(get_logger(), "mcu_viz_node 已启动: wheel_radius=%.3f",
                wheel_radius_);
}

void McuVizNode::OnMcuState(const mcu_msgs::msg::McuState::SharedPtr msg)
{
    const auto now = std::chrono::steady_clock::now();
    const rclcpp::Time stamp = this->now();

    if (!msg->online)
    {
        // 离线: 数据无效, 隐藏速度箭头; 重新上线后从 dt=0 开始积分
        has_last_update_ = false;
        PublishMarkers(*msg, false, stamp);
        return;
    }

    // 计算积分步长, 首帧/重新上线/消息中断时限制步长
    double dt = 0.0;
    if (has_last_update_)
    {
        dt = std::chrono::duration<double>(now - last_update_time_).count();
        if (dt < 0.0)
        {
            dt = 0.0;
        }
        if (dt > kMaxIntegrateDt)
        {
            dt = kMaxIntegrateDt;
        }
    }
    last_update_time_ = now;
    has_last_update_ = true;

    // 轮子转角积分 (供 URDF 轮子转动显示)
    const double left_v = msg->motion.encoder_left_velocity;
    const double right_v = msg->motion.encoder_right_velocity;
    if (dt > 0.0 && wheel_radius_ > 0.0)
    {
        left_wheel_angle_ += left_v / wheel_radius_ * dt;
        right_wheel_angle_ += right_v / wheel_radius_ * dt;
    }

    PublishImu(*msg, stamp);
    PublishJointStates(*msg, stamp);
    PublishMarkers(*msg, true, stamp);
}

void McuVizNode::PublishImu(const mcu_msgs::msg::McuState& msg,
                            const rclcpp::Time& stamp)
{
    sensor_msgs::msg::Imu imu{};
    imu.header.stamp = stamp;
    imu.header.frame_id = kImuFrame;

    // 协议没有姿态, orientation 标为不可用
    imu.orientation.w = 1.0;
    imu.orientation_covariance[0] = -1.0;

    imu.angular_velocity.x = msg.motion.imu_gyro_x;
    imu.angular_velocity.y = msg.motion.imu_gyro_y;
    imu.angular_velocity.z = msg.motion.imu_gyro_z;
    imu.linear_acceleration.x = msg.motion.imu_accel_x;
    imu.linear_acceleration.y = msg.motion.imu_accel_y;
    imu.linear_acceleration.z = msg.motion.imu_accel_z;
    imu.angular_velocity_covariance[0] = 0.01;
    imu.angular_velocity_covariance[4] = 0.01;
    imu.angular_velocity_covariance[8] = 0.01;
    imu.linear_acceleration_covariance[0] = 0.01;
    imu.linear_acceleration_covariance[4] = 0.01;
    imu.linear_acceleration_covariance[8] = 0.01;
    imu_publisher_->publish(imu);
}

void McuVizNode::PublishJointStates(const mcu_msgs::msg::McuState& msg,
                                    const rclcpp::Time& stamp)
{
    sensor_msgs::msg::JointState state{};
    state.header.stamp = stamp;
    state.name = {kLeftWheelJoint, kRightWheelJoint};
    state.position = {left_wheel_angle_, right_wheel_angle_};
    if (wheel_radius_ > 0.0)
    {
        state.velocity = {
            msg.motion.encoder_left_velocity / wheel_radius_,
            msg.motion.encoder_right_velocity / wheel_radius_};
    }
    else
    {
        state.velocity = {0.0, 0.0};
    }
    joint_state_publisher_->publish(state);
}

void McuVizNode::PublishMarkers(const mcu_msgs::msg::McuState& msg,
                                bool online, const rclcpp::Time& stamp)
{
    visualization_msgs::msg::MarkerArray array{};

    // 通用箭头样式: 从车体中心沿 +x 指向前方
    const auto make_arrow = [&](int id, const std_msgs::msg::ColorRGBA& color,
                                double length)
    {
        visualization_msgs::msg::Marker marker{};
        marker.header.frame_id = "base_footprint";
        marker.header.stamp = stamp;
        marker.ns = "velocity";
        marker.id = id;
        marker.type = visualization_msgs::msg::Marker::ARROW;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose.orientation.w = 1.0;
        marker.scale.x = 0.01;
        marker.scale.y = 0.02;
        marker.scale.z = 0.03;
        marker.color = color;
        // 负速度反向: 绕 z 轴转 pi; 长度为 0 时 scale 为 0 不显示
        if (length < 0.0)
        {
            marker.pose.orientation.z = 1.0;
            marker.pose.orientation.w = 0.0;
            length = -length;
        }
        marker.scale.x = (length > 0.0) ? length : 0.0;
        marker.pose.position.z = 0.02;
        return marker;
    };

    std_msgs::msg::ColorRGBA actual_color;
    actual_color.r = 0.1;
    actual_color.g = 0.8;
    actual_color.b = 0.2;
    actual_color.a = 0.9;

    std_msgs::msg::ColorRGBA target_color;
    target_color.r = 1.0;
    target_color.g = 0.5;
    target_color.b = 0.0;
    target_color.a = 0.9;

    const double actual_v =
        0.5 * (msg.motion.encoder_left_velocity +
               msg.motion.encoder_right_velocity);
    const double target_v = msg.status.target_linear_velocity;

    array.markers.push_back(make_arrow(0, actual_color,
                                       online ? actual_v * arrow_scale_
                                              : 0.0));
    array.markers.push_back(make_arrow(1, target_color,
                                       online ? target_v * arrow_scale_
                                              : 0.0));
    marker_publisher_->publish(array);
}

} // namespace mcu_visualization
