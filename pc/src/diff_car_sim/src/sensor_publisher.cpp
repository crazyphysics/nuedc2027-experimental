/**
 * @file sensor_publisher.cpp
 * @brief Gazebo Classic 模型插件: 发布带 bias/噪声的 /mcu_state (模拟下位机遥测)
 *
 * 发布内容:
 *   /mcu_state (mcu_msgs/McuState)  state_rate_hz (默认 100 Hz)
 *     - online = true
 *     - motion: 左右轮线速度 (m/s) + 六轴 IMU (加速度 m/s^2、角速度 rad/s)
 *     - status: 电量 100、外设状态位 (IMU/COMM0/左电机/右电机正常)
 *
 * 误差模型 (与 MCU 实车行为对标):
 *   - 陀螺/加速度计: 开机时在 [-max, +max] 内随机固定 bias, 在 [0, max] 内随机 sigma,
 *     之后每帧 = 真值 + bias + N(0, sigma);
 *   - 编码器轮速: 不加 bias, 每帧 = 真值 + N(0, sigma);
 *   - bias/sigma 只在 Load() 生成一次 (等价开机标定), Reset() 不变。
 *
 * 全部采集在物理线程的 WorldUpdate 回调里完成, 不存在跨线程访问。
 */

#include <cmath>
#include <functional>
#include <random>
#include <string>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/Joint.hh>
#include <gazebo/physics/Link.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/World.hh>
#include <gazebo_ros/node.hpp>
#include <ignition/math/Pose3.hh>
#include <ignition/math/Quaternion.hh>
#include <ignition/math/Vector3.hh>
#include <rclcpp/rclcpp.hpp>

#include "mcu_msgs/msg/mcu_state.hpp"

namespace diff_car_sim
{

// 外设状态位: IMU(bit0) | 通信口0 USB串口(bit1) | 左电机(bit4) | 右电机(bit5)
constexpr uint8_t kPeriphAllOk = 1u | 2u | 16u | 32u;

/**
 * @brief 发布 /mcu_state 的 Gazebo 模型插件
 */
class SensorPublisher : public gazebo::ModelPlugin
{
public:
    /**
     * @brief 插件初始化: 读参数, 开机标定随机 bias/sigma, 创建发布者
     * @param model 挂载的模型
     * @param sdf   plugin 标签内容
     */
    void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override
    {
        model_ = model;
        node_ = gazebo_ros::Node::Get(sdf);

        // ---- 几何与频率参数 ----
        wheel_radius_ = sdf->Get<double>("wheel_radius", 0.03).first;
        // 轮距 L 与驱动插件、MCU wheel_track 一致 (0.15 m)
        wheel_separation_ = sdf->Get<double>("wheel_separation", 0.15).first;
        state_rate_hz_ = sdf->Get<double>("state_rate_hz", 100.0).first;

        if (wheel_radius_ <= 0.0 || wheel_separation_ <= 0.0 ||
            state_rate_hz_ <= 0.0)
        {
            RCLCPP_ERROR(node_->get_logger(),
                         "sensors: invalid params (radius=%.4f sep=%.4f rate=%.1f)",
                         wheel_radius_, wheel_separation_, state_rate_hz_);
            return;
        }

        // ---- 取被测量的实体 ----
        const std::string imu_link_name =
            sdf->Get<std::string>("imu_link", "imu_link").first;
        const std::string left_name =
            sdf->Get<std::string>("left_joint", "left_wheel_joint").first;
        const std::string right_name =
            sdf->Get<std::string>("right_joint", "right_wheel_joint").first;

        imu_link_ = model_->GetLink(imu_link_name);
        left_joint_ = model_->GetJoint(left_name);
        right_joint_ = model_->GetJoint(right_name);

        if (!imu_link_ || !left_joint_ || !right_joint_)
        {
            RCLCPP_ERROR(node_->get_logger(),
                         "sensors: link '%s' or joint '%s'/'%s' not found",
                         imu_link_name.c_str(), left_name.c_str(),
                         right_name.c_str());
            return;
        }

        // ---- 开机"标定": 随机生成 bias 与 sigma ----
        const unsigned int seed = sdf->Get<unsigned int>("seed", 42u).first;
        rng_.seed(seed);

        const double gyro_bias_max =
            sdf->Get<double>("gyro_bias_max", 0.01).first;
        const double gyro_sigma_max =
            sdf->Get<double>("gyro_sigma_max", 0.005).first;
        const double accel_bias_max =
            sdf->Get<double>("accel_bias_max", 0.05).first;
        const double accel_sigma_max =
            sdf->Get<double>("accel_sigma_max", 0.05).first;
        const double wheel_sigma_max =
            sdf->Get<double>("wheel_sigma_max", 0.002).first;

        for (int i = 0; i < 3; ++i)
        {
            gyro_bias_[i] = Symmetric(gyro_bias_max);
            accel_bias_[i] = Symmetric(accel_bias_max);
        }
        gyro_sigma_ = Uniform01() * gyro_sigma_max;
        accel_sigma_ = Uniform01() * accel_sigma_max;
        wheel_sigma_ = Uniform01() * wheel_sigma_max;

        RCLCPP_INFO(node_->get_logger(),
                    "sensors: wheel_separation=%.3f m, "
                    "gyro_bias=[%.4f %.4f %.4f] rad/s, gyro_sigma=%.4f rad/s, "
                    "accel_bias=[%.3f %.3f %.3f] m/s^2, accel_sigma=%.3f m/s^2, "
                    "wheel_sigma=%.4f m/s",
                    wheel_separation_, gyro_bias_[0], gyro_bias_[1],
                    gyro_bias_[2], gyro_sigma_, accel_bias_[0],
                    accel_bias_[1], accel_bias_[2], accel_sigma_,
                    wheel_sigma_);

        state_pub_ = node_->create_publisher<mcu_msgs::msg::McuState>(
            "/mcu_state", rclcpp::QoS(10));

        update_connection_ = gazebo::event::Events::ConnectWorldUpdateBegin(
            std::bind(&SensorPublisher::OnUpdate, this));
    }

    /**
     * @brief 仿真重置: 只重置节流时间 (bias/sigma 保持不变)
     */
    void Reset() override
    {
        last_state_time_ = -1.0;
    }

private:
    /**
     * @brief 在 [-max, +max] 内均匀取值
     * @param max_value 幅值上限
     * @return 随机值
     */
    double Symmetric(double max_value)
    {
        return (2.0 * Uniform01() - 1.0) * max_value;
    }

    /**
     * @brief [0, 1] 均匀随机数
     * @return 随机值
     */
    double Uniform01()
    {
        return unit_dist_(rng_);
    }

    /**
     * @brief 零均值高斯噪声
     * @param sigma 标准差
     * @return 噪声值
     */
    double Gaussian(double sigma)
    {
        return normal_dist_(rng_) * sigma;
    }

    /**
     * @brief 每个物理步调用: 采集真值, 叠加误差, 按频率发布 /mcu_state
     */
    void OnUpdate()
    {
        const gazebo::common::Time sim_time = model_->GetWorld()->SimTime();
        const double now = sim_time.Double();

        // ---------- 采集真值 ----------
        const ignition::math::Pose3d pose = imu_link_->WorldPose();
        const ignition::math::Quaterniond rot = pose.Rot();

        // 世界系 -> IMU 系
        ignition::math::Vector3d omega =
            rot.RotateVectorReverse(imu_link_->WorldAngularVel());

        // 加速度计测比力 f = a - g (静止时 z 轴约 +9.81)
        const ignition::math::Vector3d accel_world =
            imu_link_->WorldLinearAccel() +
            ignition::math::Vector3d(0.0, 0.0, 9.81);
        ignition::math::Vector3d accel =
            rot.RotateVectorReverse(accel_world);

        // 轮关节角速度 [rad/s] * 半径 = 轮心线速度 [m/s]
        const double wheel_l_true =
            left_joint_->GetVelocity(0) * wheel_radius_;
        const double wheel_r_true =
            right_joint_->GetVelocity(0) * wheel_radius_;

        // ---------- 叠加误差 ----------
        omega.X() += gyro_bias_[0] + Gaussian(gyro_sigma_);
        omega.Y() += gyro_bias_[1] + Gaussian(gyro_sigma_);
        omega.Z() += gyro_bias_[2] + Gaussian(gyro_sigma_);

        accel.X() += accel_bias_[0] + Gaussian(accel_sigma_);
        accel.Y() += accel_bias_[1] + Gaussian(accel_sigma_);
        accel.Z() += accel_bias_[2] + Gaussian(accel_sigma_);

        const double wheel_l = wheel_l_true + Gaussian(wheel_sigma_);
        const double wheel_r = wheel_r_true + Gaussian(wheel_sigma_);

        // ---------- 轮速 -> 车体运动学 ----------
        const double linear = 0.5 * (wheel_l + wheel_r);
        const double angular = (wheel_r - wheel_l) / wheel_separation_;

        // ---------- 按频率发布 /mcu_state ----------
        if (now - last_state_time_ < 1.0 / state_rate_hz_)
        {
            return;
        }
        last_state_time_ = now;

        mcu_msgs::msg::McuState state{};
        state.online = true;
        state.motion.encoder_left_velocity = wheel_l;
        state.motion.encoder_right_velocity = wheel_r;
        state.motion.imu_accel_x = accel.X();
        state.motion.imu_accel_y = accel.Y();
        state.motion.imu_accel_z = accel.Z();
        state.motion.imu_gyro_x = omega.X();
        state.motion.imu_gyro_y = omega.Y();
        state.motion.imu_gyro_z = omega.Z();

        state.status.battery_level = 100.0;
        state.status.track_status = 0;
        state.status.running_status = 0;
        state.status.periph_status = kPeriphAllOk;
        // 仿真里目标速度直接填实测运动学量
        state.status.target_linear_velocity = linear;
        state.status.target_angular_velocity = angular;

        state_pub_->publish(state);
    }

    // 被测量对象
    gazebo::physics::ModelPtr model_;
    gazebo::physics::LinkPtr imu_link_;
    gazebo::physics::JointPtr left_joint_;
    gazebo::physics::JointPtr right_joint_;

    // 内嵌 ROS 2 节点与发布者
    gazebo_ros::Node::SharedPtr node_;
    rclcpp::Publisher<mcu_msgs::msg::McuState>::SharedPtr state_pub_;
    // 物理步回调连接句柄
    gazebo::event::ConnectionPtr update_connection_;

    // 随机数发生器
    std::mt19937 rng_;
    std::uniform_real_distribution<double> unit_dist_{0.0, 1.0};
    std::normal_distribution<double> normal_dist_{0.0, 1.0};

    // 几何与频率参数
    double wheel_radius_{0.03};
    double wheel_separation_{0.15};
    double state_rate_hz_{100.0};

    // 开机标定得到的 bias 与 sigma
    double gyro_bias_[3] = {0.0, 0.0, 0.0};
    double accel_bias_[3] = {0.0, 0.0, 0.0};
    double gyro_sigma_{0.0};
    double accel_sigma_{0.0};
    double wheel_sigma_{0.0};

    // 上次发布时刻 (仿真时间)
    double last_state_time_{-1.0};
};

} // namespace diff_car_sim

GZ_REGISTER_MODEL_PLUGIN(diff_car_sim::SensorPublisher)
