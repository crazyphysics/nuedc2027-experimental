/**
 * @file main_control_node.hpp
 * @brief 下位机主控节点: /mcu_state -> 两状态 KF 定位 -> 纯追踪/执行器 -> /cmd_vel
 *
 * 复用 shared/Module 的 interact 控制链路 (两状态 KF 定位 + path_tracker 纯追踪 +
 * actuator 斜坡限幅)。所有滤波与控制参数来自 ROS 参数 (yaml), 并支持运行期
 * 通过 rqt_reconfigure 修改 (参数变更回调热更新, 无需重新编译)。
 */
#ifndef MCU_MAIN_CONTROL_MAIN_CONTROL_NODE_HPP
#define MCU_MAIN_CONTROL_MAIN_CONTROL_NODE_HPP

#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>

#include "common/types.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "interact/interact.h"
#include "mcu_msgs/msg/mcu_state.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "tf2_ros/transform_broadcaster.h"

namespace mcu_main_control
{

/**
 * @brief 下位机主控节点
 */
class MainControlNode : public rclcpp::Node
{
public:
    /**
     * @brief 构造节点: 读参数、配置控制链路、创建 ROS 实体
     */
    MainControlNode();

private:
    /**
     * @brief 声明并读取全部参数 (含 KF 与执行器可调参数)
     */
    void LoadParameters();

    /**
     * @brief 从当前参数值组装 interact::Config
     * @return 组装好的配置
     */
    interact::Config BuildInteractConfig() const;

    /**
     * @brief 加载 path_file 指定的路径 (空则清空路径)
     */
    void LoadPath();

    /**
     * @brief /mcu_state 回调: 换算左右轮速度为 BODY 系速度并送入 interact
     * @param msg 下位机总状态
     */
    void OnMcuState(const mcu_msgs::msg::McuState::SharedPtr msg);

    /**
     * @brief 定时回调: 按实际 dt 推进 interact 并按发布节拍发布
     */
    void OnTick();

    /**
     * @brief 参数变更回调 (rqt_reconfigure 等): 校验并热更新
     * @param parameters 待设置参数列表
     * @return 设置结果
     */
    rcl_interfaces::msg::SetParametersResult OnSetParameters(
        const std::vector<rclcpp::Parameter>& parameters);

    /**
     * @brief 发布 /cmd_vel 零速度
     */
    void PublishZero();

    /**
     * @brief 发布 /cmd_vel 与 odom/TF
     */
    void PublishOutputs();

    /**
     * @brief 传感器数据是否仍在有效时间内
     * @return 新鲜返回 true
     */
    bool HasFreshSample() const;

    /**
     * @brief 节点时钟当前纳秒数
     * @return 纳秒时间戳
     */
    int64_t NowNs() const;

    /**
     * @brief 单调墙钟当前纳秒数
     * @return 纳秒时间戳
     */
    static int64_t NowSteadyNs();

    // ---------------- 控制链路 ----------------
    // interact 胶水 (定位 + 跟踪 + 执行器)
    interact::Interact interact_;
    // 路径对象, 生命周期覆盖整个跟踪过程
    common::Path path_{};
    // 是否已加载路径
    bool has_path_ = false;
    // 发布到 /mcu/path 的历史轨迹 (RViz 显示)
    nav_msgs::msg::Path viz_path_{};
    // 上一次追加轨迹点的节点时钟时刻
    int64_t last_path_ns_ = 0;
    // 是否已追加过轨迹点
    bool has_path_point_ = false;
    // 送给 interact 的输入缓存
    interact::Inputs inputs_{};

    // ---------------- 传感器/话题 ----------------
    // /mcu_state 订阅者
    rclcpp::Subscription<mcu_msgs::msg::McuState>::SharedPtr state_sub_;
    // /cmd_vel 发布者
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    // /mcu/odom 发布者
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    // /mcu/path 轨迹发布者
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    // TF 广播器
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    // 定时器
    rclcpp::TimerBase::SharedPtr tick_timer_;
    // 参数回调句柄
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
        param_callback_handle_;

    // ---------------- 节点级参数 ----------------
    // 话题名与坐标系
    std::string mcu_state_topic_;
    std::string cmd_vel_topic_;
    std::string odom_topic_;
    std::string odom_frame_;
    std::string base_frame_;
    // 是否发布 odom -> base_footprint TF
    bool publish_tf_ = true;
    // 是否发布 /cmd_vel (false 时仅做定位/融合, 不输出速度指令)
    bool publish_cmd_vel_ = true;
    // 轮距 m (左右轮速 -> 角速度)
    double wheel_track_ = 0.15;
    // 目标线速度 m/s
    double target_speed_ = 0.0;
    // 路径文件 (空表示不跟踪路径)
    std::string path_file_;
    // 定时器频率与发布频率 Hz
    double tick_rate_hz_ = 100.0;
    double publish_rate_hz_ = 100.0;
    // 传感器超时时间 s (0 关闭)
    double stale_timeout_s_ = 0.5;
    // 单拍 dt 上限 s
    double max_tick_dt_s_ = 1.0;
    // 定时器周期/发布周期 s
    double tick_period_s_ = 0.01;
    double publish_period_s_ = 0.01;
    // 跟踪前视距离 m
    double lookahead_distance_ = 0.5;
    // 轨迹采样发布周期 s (只读)
    double path_publish_period_s_ = 0.1;
    // 轨迹最大保留点数 (只读)
    int path_max_poses_ = 500;

    // ---------------- 执行器限值 ----------------
    // 与 actuator::Limits 一一对应
    double max_speed_ = 0.5;
    double max_acceleration_ = 0.5;
    double max_deceleration_ = 1.0;
    double max_omega_ = 1.0;
    double max_omega_acceleration_ = 2.0;

    // ---------------- KF (locator) 调参参数 ----------------
    // 陀螺噪声初值/上下限 rad/s
    double kf_gyro_sigma_ = 0.01;
    double kf_gyro_sigma_min_ = 1e-4;
    double kf_gyro_sigma_max_ = 0.1;
    // 零偏随机游走 (固定)
    double kf_bias_walk_sigma_ = 1e-3;
    // 噪声平滑系数
    double kf_noise_alpha_ = 0.05;
    // 静止判定参数
    double kf_stationary_linear_threshold_ = 0.02;
    double kf_stationary_angular_threshold_ = 0.05;
    double kf_stationary_chi2_gate_ = 6.63;
    double kf_stationary_gyro_allowance_ = 0.02;
    double kf_stationary_abs_gyro_bound_ = 0.05;
    double kf_stationary_slip_tolerance_ = 0.05;
    double kf_stationary_debounce_time_ = 0.5;
    double kf_stationary_exit_debounce_time_ = 0.1;
    bool kf_stationary_theta_correction_ = true;
    double kf_stationary_max_theta_correction_ = 0.02;
    // 初始状态与初始方差
    double kf_initial_theta_ = 0.0;
    double kf_initial_bias_ = 0.0;
    double kf_initial_variance_theta_ = 1e-4;
    double kf_initial_variance_bias_ = 1e-2;

    // ---------------- 运行时状态 ----------------
    // 是否收到过有效传感器样本
    bool has_sample_ = false;
    // 是否已报告过传感器超时
    bool stale_reported_ = false;
    // 上一帧有效样本的单调墙钟时刻
    int64_t last_sample_ns_ = 0;
    // 上一拍 Tick 的节点时钟时刻
    int64_t last_tick_ns_ = 0;
    // 是否已有上一拍 Tick
    bool have_last_tick_ = false;
    // 下一次发布 /cmd_vel 的节点时钟时刻
    int64_t next_publish_ns_ = 0;
    // 是否已统计过首次 Tick 的实测频率
    bool ticked_once_ = false;
};

} // namespace mcu_main_control

#endif // MCU_MAIN_CONTROL_MAIN_CONTROL_NODE_HPP
