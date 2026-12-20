/**
 * @file cmd_vel_drive.cpp
 * @brief Gazebo Classic 模型插件: 订阅 /cmd_vel 驱动差速小车左右轮
 *
 * 要点:
 * - Gazebo Classic 没有独立控制器进程, 改关节必须运行在 gzserver 内,
 *   因此做成 ModelPlugin, 由 gazebo_ros::Node::Get(sdf) 创建 ROS 2 节点;
 * - ROS 订阅回调线程与物理线程(WorldUpdate)不同, 回调只把目标速度写入
 *   std::atomic, 在 ConnectWorldUpdateBegin 回调里统一写关节;
 * - 轮关节轴为 +y, 正角速度使轮底接触点向 -x 运动, 车体向 +x 前进,
 *   左右轮同号即前进;
 * - 仅使用 linear.x 与 angular.z, 其余字段忽略。
 */

#include <atomic>
#include <functional>
#include <memory>
#include <string>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/Joint.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>

namespace diff_car_sim
{

/**
 * @brief /cmd_vel -> 差速车轮关节速度的 Gazebo 模型插件
 */
class CmdVelDrive : public gazebo::ModelPlugin
{
public:
    /**
     * @brief 插件初始化: 读取 SDF 参数, 创建节点与订阅, 注册物理步回调
     * @param model 挂载的模型
     * @param sdf   plugin 标签内容
     */
    void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override
    {
        model_ = model;
        node_ = gazebo_ros::Node::Get(sdf);

        wheel_radius_ = sdf->Get<double>("wheel_radius", 0.03).first;
        // 轮距 L 与 MCU 固件 wheel_track 一致 (0.15 m)
        wheel_separation_ = sdf->Get<double>("wheel_separation", 0.15).first;

        const std::string left_name =
            sdf->Get<std::string>("left_joint", "left_wheel_joint").first;
        const std::string right_name =
            sdf->Get<std::string>("right_joint", "right_wheel_joint").first;
        left_joint_ = model_->GetJoint(left_name);
        right_joint_ = model_->GetJoint(right_name);

        if (!left_joint_ || !right_joint_)
        {
            RCLCPP_ERROR(node_->get_logger(),
                         "cmd_vel_drive: wheel joint '%s' or '%s' not found",
                         left_name.c_str(), right_name.c_str());
            return;
        }

        sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", rclcpp::QoS(1),
            [this](geometry_msgs::msg::Twist::SharedPtr msg)
            {
                cmd_linear_.store(msg->linear.x);
                cmd_angular_.store(msg->angular.z);
            });

        update_connection_ = gazebo::event::Events::ConnectWorldUpdateBegin(
            std::bind(&CmdVelDrive::OnUpdate, this));
    }

    /**
     * @brief 仿真重置: 丢掉旧指令, 避免重置后小车自己跑
     */
    void Reset() override
    {
        cmd_linear_.store(0.0);
        cmd_angular_.store(0.0);
    }

private:
    /**
     * @brief 每个物理步调用: (v, w) -> 左右轮角速度并写入关节
     */
    void OnUpdate()
    {
        const double linear = cmd_linear_.load();
        const double angular = cmd_angular_.load();
        const double half_separation = wheel_separation_ / 2.0;

        // 差速运动学:
        //   左轮线速度 v_l = v - w * L/2, 右轮线速度 v_r = v + w * L/2
        //   关节角速度 = 轮线速度 / 轮半径
        left_joint_->SetVelocity(
            0, (linear - angular * half_separation) / wheel_radius_);
        right_joint_->SetVelocity(
            0, (linear + angular * half_separation) / wheel_radius_);
    }

    // 挂载模型与左右轮关节 (生命周期归 Gazebo 所有)
    gazebo::physics::ModelPtr model_;
    gazebo::physics::JointPtr left_joint_;
    gazebo::physics::JointPtr right_joint_;

    // 内嵌 ROS 2 节点与订阅
    gazebo_ros::Node::SharedPtr node_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_;
    // 物理步回调连接句柄
    gazebo::event::ConnectionPtr update_connection_;

    // 跨线程传递的目标速度: ROS 回调写, 物理线程读
    std::atomic<double> cmd_linear_{0.0};
    std::atomic<double> cmd_angular_{0.0};

    // 轮半径 m
    double wheel_radius_{0.03};
    // 轮距 m
    double wheel_separation_{0.15};
};

} // namespace diff_car_sim

GZ_REGISTER_MODEL_PLUGIN(diff_car_sim::CmdVelDrive)
