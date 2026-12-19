/**
 * @file main_control_node.cpp
 * @brief 下位机主控节点实现
 */
#include "mcu_main_control/main_control_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>

#include "path_loader/loader.h"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"

namespace mcu_main_control
{

namespace
{

// 参数默认值
constexpr double kDefaultTickRateHz = 100.0;
constexpr double kDefaultPublishRateHz = 100.0;
constexpr double kDefaultStaleTimeoutS = 0.5;
constexpr double kDefaultMaxTickDt = 1.0;
constexpr double kDefaultLookaheadDistance = 0.5;
constexpr double kDefaultWheelTrack = 0.15;

/**
 * @brief 构造带描述的 ROS 参数描述符 (rqt_reconfigure 显示用)
 * @param description 参数说明
 * @param read_only   是否只读 (运行期不可修改)
 * @return 参数描述符
 */
rcl_interfaces::msg::ParameterDescriptor MakeDescriptor(
    const std::string& description, bool read_only = false)
{
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;
    descriptor.read_only = read_only;
    return descriptor;
}

/**
 * @brief 有限且非负
 * @param value 待检查值
 * @return 合法返回 true
 */
bool IsFiniteNonNegative(double value)
{
    return std::isfinite(value) && value >= 0.0;
}

/**
 * @brief 周期秒转换为纳秒
 * @param period_s 周期, s
 * @return 纳秒数; 非法返回 0
 */
int64_t PeriodToNs(double period_s)
{
    if (!std::isfinite(period_s) || period_s <= 0.0)
    {
        return 0;
    }
    return static_cast<int64_t>(std::llround(period_s * 1.0e9));
}

} // namespace

MainControlNode::MainControlNode()
: rclcpp::Node("mcu_main_control")
{
    LoadParameters();

    // 配置 interact (定位/跟踪/执行器), 必须在任何 Tick 之前
    interact_.SetConfig(BuildInteractConfig());
    interact_.SetTargetSpeed(static_cast<float>(target_speed_));

    // 加载可选路径
    LoadPath();

    // ROS 实体
    state_sub_ = create_subscription<mcu_msgs::msg::McuState>(
        mcu_state_topic_, rclcpp::QoS(10),
        [this](const mcu_msgs::msg::McuState::SharedPtr msg)
        {
            OnMcuState(msg);
        });
    cmd_pub_ =
        create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_, 1);
    odom_pub_ =
        create_publisher<nav_msgs::msg::Odometry>(odom_topic_, 10);
    path_pub_ =
        create_publisher<nav_msgs::msg::Path>("/mcu/path", 10);
    viz_path_.header.frame_id = odom_frame_;
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    tick_timer_ = rclcpp::create_timer(
        this, get_clock(), rclcpp::Duration::from_seconds(tick_period_s_),
        std::bind(&MainControlNode::OnTick, this));

    // 参数热更新回调 (rqt_reconfigure)
    param_callback_handle_ = add_on_set_parameters_callback(
        std::bind(&MainControlNode::OnSetParameters, this,
                  std::placeholders::_1));

    next_publish_ns_ = NowNs();

    RCLCPP_INFO(
        get_logger(),
        "mcu_main_control 已启动: target_speed=%.3f m/s, tick=%.1f Hz, "
        "publish=%.1f Hz, stale_timeout=%.2f s, lookahead=%.3f m, "
        "wheel_track=%.3f m, publish_cmd_vel=%s, path=%s",
        target_speed_, 1.0 / tick_period_s_, 1.0 / publish_period_s_,
        stale_timeout_s_, lookahead_distance_, wheel_track_,
        publish_cmd_vel_ ? "true" : "false",
        has_path_ ? "已加载" : "无");
}

void MainControlNode::LoadParameters()
{
    // ---- 只读参数: 话题与坐标系 ----
    mcu_state_topic_ = declare_parameter<std::string>(
        "mcu_state_topic", "/mcu_state",
        MakeDescriptor("下位机状态话题", true));
    cmd_vel_topic_ = declare_parameter<std::string>(
        "cmd_vel_topic", "/cmd_vel",
        MakeDescriptor("速度指令发布话题", true));
    odom_topic_ = declare_parameter<std::string>(
        "odom_topic", "/mcu/odom",
        MakeDescriptor("里程计发布话题", true));
    odom_frame_ = declare_parameter<std::string>(
        "odom_frame", "odom", MakeDescriptor("odom 坐标系名", true));
    base_frame_ = declare_parameter<std::string>(
        "base_frame", "base_footprint",
        MakeDescriptor("车体坐标系名", true));

    publish_tf_ = declare_parameter<bool>(
        "publish_tf", true,
        MakeDescriptor("是否发布 odom -> base_frame TF"));
    publish_cmd_vel_ = declare_parameter<bool>(
        "publish_cmd_vel", true,
        MakeDescriptor("是否发布 /cmd_vel; false 时仅做定位/滤波, 不输出速度指令"));

    // ---- 只读频率参数 ----
    tick_rate_hz_ = declare_parameter<double>(
        "tick_rate_hz", kDefaultTickRateHz,
        MakeDescriptor("interact Tick 频率 Hz", true));
    if (!std::isfinite(tick_rate_hz_) || tick_rate_hz_ <= 0.0)
    {
        RCLCPP_ERROR(get_logger(), "参数 tick_rate_hz 非法, 回落到 %.1f Hz",
                     kDefaultTickRateHz);
        tick_rate_hz_ = kDefaultTickRateHz;
    }
    tick_period_s_ = 1.0 / tick_rate_hz_;

    publish_rate_hz_ = declare_parameter<double>(
        "publish_rate_hz", kDefaultPublishRateHz,
        MakeDescriptor("发布频率 Hz", true));
    if (!std::isfinite(publish_rate_hz_) || publish_rate_hz_ <= 0.0)
    {
        RCLCPP_ERROR(get_logger(), "参数 publish_rate_hz 非法, 回落到 %.1f Hz",
                     kDefaultPublishRateHz);
        publish_rate_hz_ = kDefaultPublishRateHz;
    }
    if (publish_rate_hz_ > tick_rate_hz_)
    {
        RCLCPP_WARN(get_logger(), "publish_rate_hz 大于 tick_rate_hz, 钳到 tick 频率");
        publish_rate_hz_ = tick_rate_hz_;
    }
    publish_period_s_ = 1.0 / publish_rate_hz_;

    // ---- 可热更新参数: 节点级 ----
    stale_timeout_s_ = declare_parameter<double>(
        "stale_timeout", kDefaultStaleTimeoutS,
        MakeDescriptor("超过该时间无有效样本则暂停控制并发布零速度 s, 0 关闭"));
    if (!IsFiniteNonNegative(stale_timeout_s_))
    {
        stale_timeout_s_ = kDefaultStaleTimeoutS;
    }
    max_tick_dt_s_ = declare_parameter<double>(
        "max_tick_dt", kDefaultMaxTickDt,
        MakeDescriptor("单拍 dt 上限 s, 仅拦截时钟重置/长阻塞"));
    if (!std::isfinite(max_tick_dt_s_) || max_tick_dt_s_ <= 0.0)
    {
        max_tick_dt_s_ = kDefaultMaxTickDt;
    }
    wheel_track_ = declare_parameter<double>(
        "wheel_track", kDefaultWheelTrack,
        MakeDescriptor("两轮中心距 m (左右轮速差 -> 角速度)"));
    if (!std::isfinite(wheel_track_) || wheel_track_ <= 0.0)
    {
        wheel_track_ = kDefaultWheelTrack;
    }

    target_speed_ = declare_parameter<double>(
        "target_speed", 0.0,
        MakeDescriptor("目标线速度 m/s, 钳到 [0, max_speed]"));
    if (!IsFiniteNonNegative(target_speed_))
    {
        target_speed_ = 0.0;
    }
    path_file_ = declare_parameter<std::string>(
        "path_file", "", MakeDescriptor("可选 .path 路径文件, 空表示直行"));
    path_publish_period_s_ = declare_parameter<double>(
        "path_publish_period", 0.1,
        MakeDescriptor("轨迹采样发布周期 s", true));
    if (!std::isfinite(path_publish_period_s_) ||
        path_publish_period_s_ <= 0.0)
    {
        path_publish_period_s_ = 0.1;
    }
    path_max_poses_ = declare_parameter<int>(
        "path_max_poses", 500,
        MakeDescriptor("轨迹最大保留点数", true));
    if (path_max_poses_ <= 0)
    {
        path_max_poses_ = 500;
    }

    lookahead_distance_ = declare_parameter<double>(
        "lookahead_distance", kDefaultLookaheadDistance,
        MakeDescriptor("纯追踪前视距离 m"));
    if (!std::isfinite(lookahead_distance_) || lookahead_distance_ <= 0.0)
    {
        lookahead_distance_ = kDefaultLookaheadDistance;
    }

    // ---- 执行器限值 ----
    const actuator::Limits defaults{};
    max_speed_ = declare_parameter<double>(
        "max_speed", defaults.max_speed,
        MakeDescriptor("最大线速度 m/s"));
    max_acceleration_ = declare_parameter<double>(
        "max_acceleration", defaults.max_acceleration,
        MakeDescriptor("最大线加速度 m/s^2"));
    max_deceleration_ = declare_parameter<double>(
        "max_deceleration", defaults.max_deceleration,
        MakeDescriptor("最大线减速度 m/s^2"));
    max_omega_ = declare_parameter<double>(
        "max_omega", defaults.max_omega,
        MakeDescriptor("最大角速度 rad/s"));
    max_omega_acceleration_ = declare_parameter<double>(
        "max_omega_acceleration", defaults.max_omega_acceleration,
        MakeDescriptor("最大角加速度 rad/s^2"));
    if (!IsFiniteNonNegative(max_speed_)) max_speed_ = defaults.max_speed;
    if (!IsFiniteNonNegative(max_acceleration_)) max_acceleration_ = defaults.max_acceleration;
    if (!IsFiniteNonNegative(max_deceleration_)) max_deceleration_ = defaults.max_deceleration;
    if (!IsFiniteNonNegative(max_omega_)) max_omega_ = defaults.max_omega;
    if (!IsFiniteNonNegative(max_omega_acceleration_)) max_omega_acceleration_ = defaults.max_omega_acceleration;

    if (target_speed_ > max_speed_)
    {
        RCLCPP_WARN(get_logger(), "target_speed 超过 max_speed, 钳位到 %.3f",
                    max_speed_);
        target_speed_ = max_speed_;
    }

    // ---- 两状态 KF 调参参数 (locator::position::Config) ----
    const locator::position::Config kf_defaults{};
    kf_gyro_sigma_ = declare_parameter<double>(
        "kf.gyro_sigma", kf_defaults.gyro_sigma,
        MakeDescriptor("陀螺噪声标准差初值/回退 rad/s"));
    kf_gyro_sigma_min_ = declare_parameter<double>(
        "kf.gyro_sigma_min", kf_defaults.gyro_sigma_min,
        MakeDescriptor("陀螺噪声动态估计下限 rad/s"));
    kf_gyro_sigma_max_ = declare_parameter<double>(
        "kf.gyro_sigma_max", kf_defaults.gyro_sigma_max,
        MakeDescriptor("陀螺噪声动态估计上限 rad/s"));
    kf_bias_walk_sigma_ = declare_parameter<double>(
        "kf.bias_walk_sigma", kf_defaults.bias_walk_sigma,
        MakeDescriptor("零偏随机游走强度 rad/s (固定, 不自适应)"));
    kf_noise_alpha_ = declare_parameter<double>(
        "kf.noise_alpha", kf_defaults.noise_alpha,
        MakeDescriptor("陀螺噪声估计指数平滑系数 (0,1]"));
    kf_stationary_linear_threshold_ = declare_parameter<double>(
        "kf.stationary_linear_threshold",
        kf_defaults.stationary_linear_threshold,
        MakeDescriptor("静止判定: 线速度阈值 m/s"));
    kf_stationary_angular_threshold_ = declare_parameter<double>(
        "kf.stationary_angular_threshold",
        kf_defaults.stationary_angular_threshold,
        MakeDescriptor("静止判定: 轮速角速度阈值 rad/s"));
    kf_stationary_chi2_gate_ = declare_parameter<double>(
        "kf.stationary_chi2_gate", kf_defaults.stationary_chi2_gate,
        MakeDescriptor("静止判定: 陀螺一致性 chi2 门限"));
    kf_stationary_gyro_allowance_ = declare_parameter<double>(
        "kf.stationary_gyro_allowance", kf_defaults.stationary_gyro_allowance,
        MakeDescriptor("静止判定: 零偏漂移容许量 rad/s"));
    kf_stationary_abs_gyro_bound_ = declare_parameter<double>(
        "kf.stationary_abs_gyro_bound", kf_defaults.stationary_abs_gyro_bound,
        MakeDescriptor("静止判定: 一致性绝对上限 rad/s"));
    kf_stationary_debounce_time_ = declare_parameter<double>(
        "kf.stationary_debounce_time", kf_defaults.stationary_debounce_time,
        MakeDescriptor("静止判定: 持续时间去抖 s"));
    kf_stationary_slip_tolerance_ = declare_parameter<double>(
        "kf.stationary_slip_tolerance",
        kf_defaults.stationary_slip_tolerance,
        MakeDescriptor("静止判定: 轮速与陀螺角速度一致性容差 rad/s"));
    kf_stationary_exit_debounce_time_ = declare_parameter<double>(
        "kf.stationary_exit_debounce_time",
        kf_defaults.stationary_exit_debounce_time,
        MakeDescriptor("静止判定: 退出静止迟滞时间 s"));
    kf_stationary_theta_correction_ = declare_parameter<bool>(
        "kf.stationary_theta_correction",
        kf_defaults.stationary_theta_correction,
        MakeDescriptor("进入静止首拍是否允许顺带修正航向"));
    kf_stationary_max_theta_correction_ = declare_parameter<double>(
        "kf.stationary_max_theta_correction",
        kf_defaults.stationary_max_theta_correction,
        MakeDescriptor("进入静止首拍允许的最大航向修正 rad"));
    kf_initial_theta_ = declare_parameter<double>(
        "kf.initial_theta", 0.0, MakeDescriptor("KF 初始航向 rad"));
    kf_initial_bias_ = declare_parameter<double>(
        "kf.initial_bias", 0.0, MakeDescriptor("KF 初始陀螺零偏 rad/s"));
    kf_initial_variance_theta_ = declare_parameter<double>(
        "kf.initial_variance_theta", kf_defaults.initial_variance(0),
        MakeDescriptor("KF 航向初始方差 rad^2"));
    kf_initial_variance_bias_ = declare_parameter<double>(
        "kf.initial_variance_bias", kf_defaults.initial_variance(1),
        MakeDescriptor("KF 零偏初始方差 (rad/s)^2"));
}

interact::Config MainControlNode::BuildInteractConfig() const
{
    interact::Config config;
    config.lookahead_distance = static_cast<float>(lookahead_distance_);

    config.actuator = actuator::Limits{};
    config.actuator.min_speed = 0.0F;
    config.actuator.max_speed = static_cast<float>(max_speed_);
    config.actuator.max_acceleration =
        static_cast<float>(max_acceleration_);
    config.actuator.max_deceleration =
        static_cast<float>(max_deceleration_);
    config.actuator.max_omega = static_cast<float>(max_omega_);
    config.actuator.max_omega_acceleration =
        static_cast<float>(max_omega_acceleration_);

    auto& locator = config.locator;
    locator.initial_state(locator::position::kTheta) = static_cast<float>(kf_initial_theta_);
    locator.initial_state(locator::position::kGyroBias) = static_cast<float>(kf_initial_bias_);
    locator.initial_variance(locator::position::kTheta) =
        static_cast<float>(kf_initial_variance_theta_);
    locator.initial_variance(locator::position::kGyroBias) =
        static_cast<float>(kf_initial_variance_bias_);
    locator.gyro_sigma = static_cast<float>(kf_gyro_sigma_);
    locator.gyro_sigma_min = static_cast<float>(kf_gyro_sigma_min_);
    locator.gyro_sigma_max = static_cast<float>(kf_gyro_sigma_max_);
    locator.bias_walk_sigma = static_cast<float>(kf_bias_walk_sigma_);
    locator.noise_alpha = static_cast<float>(kf_noise_alpha_);
    locator.stationary_linear_threshold =
        static_cast<float>(kf_stationary_linear_threshold_);
    locator.stationary_angular_threshold =
        static_cast<float>(kf_stationary_angular_threshold_);
    locator.stationary_chi2_gate =
        static_cast<float>(kf_stationary_chi2_gate_);
    locator.stationary_gyro_allowance =
        static_cast<float>(kf_stationary_gyro_allowance_);
    locator.stationary_abs_gyro_bound =
        static_cast<float>(kf_stationary_abs_gyro_bound_);
    locator.stationary_debounce_time =
        static_cast<float>(kf_stationary_debounce_time_);
    locator.stationary_slip_tolerance =
        static_cast<float>(kf_stationary_slip_tolerance_);
    locator.stationary_exit_debounce_time =
        static_cast<float>(kf_stationary_exit_debounce_time_);
    locator.stationary_theta_correction =
        kf_stationary_theta_correction_;
    locator.stationary_max_theta_correction =
        static_cast<float>(kf_stationary_max_theta_correction_);
    return config;
}

void MainControlNode::LoadPath()
{
    if (path_file_.empty())
    {
        has_path_ = false;
        interact_.SetPath(nullptr);
        return;
    }

    const path_loader::LoadStatus status =
        path_loader::LoadFromFile(path_file_.c_str(), &path_);
    if (status == path_loader::LoadStatus::kOk)
    {
        has_path_ = true;
        interact_.SetPath(&path_);
        RCLCPP_INFO(get_logger(),
                    "已加载路径 '%s': %zu 个片段, repetition=%u, shape=%u",
                    path_file_.c_str(), path_.segments.size(),
                    static_cast<unsigned>(path_.repetition),
                    static_cast<unsigned>(path_.shape));
    }
    else
    {
        has_path_ = false;
        interact_.SetPath(nullptr);
        RCLCPP_ERROR(get_logger(),
                     "路径文件 '%s' 解析失败 (LoadStatus=%d), 按无路径直行",
                     path_file_.c_str(), static_cast<int>(status));
    }
}

void MainControlNode::OnMcuState(
    const mcu_msgs::msg::McuState::SharedPtr msg)
{
    // 下位机离线快照数据无效, 不刷新样本时刻 (触发超时保护)
    if (!msg->online)
    {
        return;
    }

    const double left_v = msg->motion.encoder_left_velocity;
    const double right_v = msg->motion.encoder_right_velocity;

    // 编码器正运动学 -> BODY 系速度:
    //   linear  = (v_l + v_r) / 2
    //   angular = (v_r - v_l) / wheel_track (只用于静止检测)
    inputs_.encoder.linear = static_cast<float>(0.5 * (left_v + right_v));
    inputs_.encoder.angular = static_cast<float>(
        (right_v - left_v) / wheel_track_);
    // 陀螺 z 原始读数 (含零偏, 由 KF 在线估计)
    inputs_.gyro_z = static_cast<float>(msg->motion.imu_gyro_z);
    interact_.SetInputs(inputs_);

    if (!has_sample_)
    {
        has_sample_ = true;
        RCLCPP_INFO(get_logger(), "收到首帧有效下位机状态, 开始控制");
    }
    else if (stale_reported_)
    {
        RCLCPP_INFO(get_logger(), "下位机状态恢复, 继续控制");
        stale_reported_ = false;
    }

    // 接收时刻用单调墙钟, 避免仿真时钟跳变导致超时误判
    last_sample_ns_ = NowSteadyNs();
}

void MainControlNode::OnTick()
{
    const int64_t now_ns = NowNs();

    // dt 使用两次 Tick 之间的实际经过时间
    float dt = 0.0F;
    if (have_last_tick_ && now_ns > last_tick_ns_)
    {
        dt = static_cast<float>(
            static_cast<double>(now_ns - last_tick_ns_) * 1.0e-9);
        if (static_cast<double>(dt) > max_tick_dt_s_)
        {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000,
                "Tick 间隔 %.3f s 超过 max_tick_dt=%.2f s, 按上限截断",
                dt, max_tick_dt_s_);
            dt = static_cast<float>(max_tick_dt_s_);
        }
    }
    have_last_tick_ = true;
    last_tick_ns_ = now_ns;

    const bool should_publish = (now_ns >= next_publish_ns_);

    if (!HasFreshSample())
    {
        if (has_sample_ && !stale_reported_)
        {
            RCLCPP_WARN(get_logger(),
                        "下位机状态超过 %.2f s 未更新, 暂停控制并发布零速度",
                        stale_timeout_s_);
            stale_reported_ = true;
        }
        if (should_publish)
        {
            // publish_cmd_vel=false 时不发布任何速度指令 (纯定位/滤波模式)
            if (publish_cmd_vel_)
            {
                PublishZero();
            }
            next_publish_ns_ = now_ns + PeriodToNs(publish_period_s_);
        }
        return;
    }

    if (dt > 0.0F)
    {
        interact_.Tick(dt);

        const locator::position::Locator& locator = interact_.GetLocator();
        const locator::position::Health& health = locator.GetHealth();
        const common::Pose& pose = interact_.GetPose();
        RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), 1000,
            "pose=(%.3f, %.3f, %.1f deg) tracking=%d finished=%d -> "
            "v=%.2f m/s, w=%.2f rad/s | stationary=%d bias=%.4f "
            "bias_updates=%u gz=%.3f enc_w=%.3f",
            static_cast<double>(pose.px), static_cast<double>(pose.py),
            static_cast<double>(pose.yaw) * 180.0 / 3.14159265358979,
            interact_.IsTracking() ? 1 : 0, interact_.IsFinished() ? 1 : 0,
            static_cast<double>(interact_.GetOutputs().chassis.linear),
            static_cast<double>(interact_.GetOutputs().chassis.angular),
            health.stationary ? 1 : 0,
            static_cast<double>(
                locator.GetState()(locator::position::kGyroBias)),
            static_cast<unsigned>(health.bias_updates),
            static_cast<double>(inputs_.gyro_z),
            static_cast<double>(inputs_.encoder.angular));

        if (!ticked_once_)
        {
            ticked_once_ = true;
            RCLCPP_INFO(
                get_logger(), "首次 Tick: 实测 dt=%.4f s (约 %.1f Hz)",
                static_cast<double>(dt), 1.0 / static_cast<double>(dt));
        }
    }

    if (should_publish)
    {
        PublishOutputs();
        next_publish_ns_ = now_ns + PeriodToNs(publish_period_s_);
    }
}

rcl_interfaces::msg::SetParametersResult MainControlNode::OnSetParameters(
    const std::vector<rclcpp::Parameter>& parameters)
{
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    // 收集本次修改的新值并校验
    std::map<std::string, double> new_doubles;
    std::map<std::string, std::string> new_strings;

    for (const auto& param : parameters)
    {
        const std::string& name = param.get_name();
        if (param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE)
        {
            const double value = param.as_double();
            if (!std::isfinite(value))
            {
                result.successful = false;
                result.reason = name + " 必须为有限数值";
                return result;
            }
            // 非负/正数约束
            const bool must_positive =
                (name == "lookahead_distance" || name == "wheel_track" ||
                 name == "max_tick_dt" || name == "kf.gyro_sigma" ||
                 name == "kf.gyro_sigma_min" || name == "kf.gyro_sigma_max" ||
                 name == "kf.stationary_chi2_gate" ||
                 name == "kf.stationary_abs_gyro_bound" ||
                 name == "kf.noise_alpha");
            if (must_positive && !(value > 0.0))
            {
                result.successful = false;
                result.reason = name + " 必须大于 0";
                return result;
            }
            const bool must_non_negative =
                (name == "target_speed" || name == "stale_timeout" ||
                 name == "max_speed" || name == "max_acceleration" ||
                 name == "max_deceleration" || name == "max_omega" ||
                 name == "max_omega_acceleration" ||
                 name == "kf.bias_walk_sigma" ||
                 name == "kf.stationary_linear_threshold" ||
                 name == "kf.stationary_angular_threshold" ||
                 name == "kf.stationary_gyro_allowance" ||
                 name == "kf.stationary_slip_tolerance" ||
                 name == "kf.stationary_debounce_time" ||
                 name == "kf.stationary_exit_debounce_time" ||
                 name == "kf.stationary_max_theta_correction" ||
                 name == "kf.initial_variance_theta" ||
                 name == "kf.initial_variance_bias");
            if (must_non_negative && value < 0.0)
            {
                result.successful = false;
                result.reason = name + " 不能为负";
                return result;
            }
            if (name == "kf.noise_alpha" && value > 1.0)
            {
                result.successful = false;
                result.reason = "kf.noise_alpha 必须在 (0, 1]";
                return result;
            }
            new_doubles[name] = value;
        }
        else if (param.get_type() ==
                 rclcpp::ParameterType::PARAMETER_STRING)
        {
            new_strings[param.get_name()] = param.as_string();
        }
        else if (param.get_type() == rclcpp::ParameterType::PARAMETER_BOOL)
        {
            if (param.get_name() == "publish_tf")
            {
                publish_tf_ = param.as_bool();
            }
            else if (param.get_name() == "publish_cmd_vel")
            {
                publish_cmd_vel_ = param.as_bool();
                RCLCPP_INFO(get_logger(),
                            "publish_cmd_vel 已切换为 %s",
                            publish_cmd_vel_ ? "true (发布 /cmd_vel)"
                                             : "false (仅定位/滤波)");
            }
            else if (param.get_name() == "kf.stationary_theta_correction")
            {
                kf_stationary_theta_correction_ = param.as_bool();
                // 布尔参数不放入 new_doubles, 这里直接标记需要重建配置
                new_doubles["kf.stationary_theta_correction"] =
                    kf_stationary_theta_correction_ ? 1.0 : 0.0;
            }
        }
    }

    // 交叉约束校验: 上下限关系
    const auto pick = [&](const std::string& name, double current)
    {
        const auto it = new_doubles.find(name);
        return (it != new_doubles.end()) ? it->second : current;
    };
    const double gyro_min = pick("kf.gyro_sigma_min", kf_gyro_sigma_min_);
    const double gyro_max = pick("kf.gyro_sigma_max", kf_gyro_sigma_max_);
    if (gyro_max < gyro_min)
    {
        result.successful = false;
        result.reason = "kf.gyro_sigma_max 不能小于 kf.gyro_sigma_min";
        return result;
    }
    // 初始噪声初值超出 [min, max] 不算错误: locator 内部会夹紧

    // 提交参数并判断需要热更新哪些部分
    bool kf_or_tracking_changed = false;
    bool target_changed = false;
    bool path_changed = false;

    for (const auto& [name, value] : new_doubles)
    {
        if (name == "stale_timeout") { stale_timeout_s_ = value; }
        else if (name == "max_tick_dt") { max_tick_dt_s_ = value; }
        else if (name == "wheel_track") { wheel_track_ = value; }
        else if (name == "target_speed")
        {
            target_speed_ = value;
            target_changed = true;
        }
        else if (name == "lookahead_distance")
        {
            lookahead_distance_ = value;
            kf_or_tracking_changed = true;
        }
        else if (name == "max_speed") { max_speed_ = value; kf_or_tracking_changed = true; }
        else if (name == "max_acceleration") { max_acceleration_ = value; kf_or_tracking_changed = true; }
        else if (name == "max_deceleration") { max_deceleration_ = value; kf_or_tracking_changed = true; }
        else if (name == "max_omega") { max_omega_ = value; kf_or_tracking_changed = true; }
        else if (name == "max_omega_acceleration") { max_omega_acceleration_ = value; kf_or_tracking_changed = true; }
        else if (name == "kf.gyro_sigma") { kf_gyro_sigma_ = value; kf_or_tracking_changed = true; }
        else if (name == "kf.gyro_sigma_min") { kf_gyro_sigma_min_ = value; kf_or_tracking_changed = true; }
        else if (name == "kf.gyro_sigma_max") { kf_gyro_sigma_max_ = value; kf_or_tracking_changed = true; }
        else if (name == "kf.bias_walk_sigma") { kf_bias_walk_sigma_ = value; kf_or_tracking_changed = true; }
        else if (name == "kf.noise_alpha") { kf_noise_alpha_ = value; kf_or_tracking_changed = true; }
        else if (name == "kf.stationary_linear_threshold") { kf_stationary_linear_threshold_ = value; kf_or_tracking_changed = true; }
        else if (name == "kf.stationary_angular_threshold") { kf_stationary_angular_threshold_ = value; kf_or_tracking_changed = true; }
        else if (name == "kf.stationary_chi2_gate") { kf_stationary_chi2_gate_ = value; kf_or_tracking_changed = true; }
        else if (name == "kf.stationary_gyro_allowance") { kf_stationary_gyro_allowance_ = value; kf_or_tracking_changed = true; }
        else if (name == "kf.stationary_abs_gyro_bound") { kf_stationary_abs_gyro_bound_ = value; kf_or_tracking_changed = true; }
        else if (name == "kf.stationary_debounce_time") { kf_stationary_debounce_time_ = value; kf_or_tracking_changed = true; }
        else if (name == "kf.stationary_slip_tolerance") { kf_stationary_slip_tolerance_ = value; kf_or_tracking_changed = true; }
        else if (name == "kf.stationary_exit_debounce_time") { kf_stationary_exit_debounce_time_ = value; kf_or_tracking_changed = true; }
        else if (name == "kf.stationary_max_theta_correction") { kf_stationary_max_theta_correction_ = value; kf_or_tracking_changed = true; }
        else if (name == "kf.stationary_theta_correction") { kf_or_tracking_changed = true; }
        else if (name == "kf.initial_theta") { kf_initial_theta_ = value; kf_or_tracking_changed = true; }
        else if (name == "kf.initial_bias") { kf_initial_bias_ = value; kf_or_tracking_changed = true; }
        else if (name == "kf.initial_variance_theta") { kf_initial_variance_theta_ = value; kf_or_tracking_changed = true; }
        else if (name == "kf.initial_variance_bias") { kf_initial_variance_bias_ = value; kf_or_tracking_changed = true; }
    }

    for (const auto& [name, value] : new_strings)
    {
        if (name == "path_file")
        {
            path_file_ = value;
            path_changed = true;
        }
    }

    // 目标速度夹到 max_speed
    if (target_speed_ > max_speed_)
    {
        target_speed_ = max_speed_;
    }

    if (path_changed)
    {
        LoadPath();
    }
    if (kf_or_tracking_changed)
    {
        // interact::SetConfig 会重新初始化 locator (位姿清零并重启路径跟踪)
        interact_.SetConfig(BuildInteractConfig());
        interact_.SetTargetSpeed(static_cast<float>(target_speed_));
        RCLCPP_INFO(get_logger(),
                    "参数已热更新: 控制链路已重新初始化 (位姿清零)");
    }
    else if (target_changed)
    {
        interact_.SetTargetSpeed(static_cast<float>(target_speed_));
        RCLCPP_INFO(get_logger(), "目标速度已更新: %.3f m/s", target_speed_);
    }

    return result;
}

void MainControlNode::PublishZero()
{
    cmd_pub_->publish(geometry_msgs::msg::Twist{});
}

void MainControlNode::PublishOutputs()
{
    const rclcpp::Time stamp = now();

    // /cmd_vel (publish_cmd_vel=false 时不发布任何速度指令)
    const interact::Chassis& chassis = interact_.GetOutputs().chassis;
    if (publish_cmd_vel_)
    {
        geometry_msgs::msg::Twist twist{};
        twist.linear.x = chassis.linear;
        twist.angular.z = chassis.angular;
        cmd_pub_->publish(twist);
    }

    // /mcu/odom
    const locator::position::Output output = interact_.GetLocator().GetOutput();
    nav_msgs::msg::Odometry odom{};
    odom.header.stamp = stamp;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    odom.pose.pose.position.x = output.px;
    odom.pose.pose.position.y = output.py;
    odom.pose.pose.position.z = 0.0;
    odom.pose.pose.orientation.z = std::sin(output.theta * 0.5);
    odom.pose.pose.orientation.w = std::cos(output.theta * 0.5);
    odom.twist.twist.linear.x = output.vx;
    odom.twist.twist.angular.z = output.omega;
    odom.pose.covariance[0] = 0.01;
    odom.pose.covariance[7] = 0.01;
    odom.pose.covariance[35] = 0.05;
    odom.twist.covariance[0] = 0.01;
    odom.twist.covariance[35] = 0.05;
    odom_pub_->publish(odom);

    // /mcu/path 历史轨迹 (按周期采样)
    const int64_t stamp_ns = stamp.nanoseconds();
    const int64_t period_ns =
        static_cast<int64_t>(path_publish_period_s_ * 1.0e9);
    if (!has_path_point_ || stamp_ns - last_path_ns_ >= period_ns)
    {
        has_path_point_ = true;
        last_path_ns_ = stamp_ns;
        geometry_msgs::msg::PoseStamped pose_stamped{};
        pose_stamped.header.stamp = stamp;
        pose_stamped.header.frame_id = odom_frame_;
        pose_stamped.pose = odom.pose.pose;
        viz_path_.header.stamp = stamp;
        viz_path_.poses.push_back(pose_stamped);
        if (static_cast<int>(viz_path_.poses.size()) > path_max_poses_)
        {
            viz_path_.poses.erase(
                viz_path_.poses.begin(),
                viz_path_.poses.begin() +
                    (static_cast<int>(viz_path_.poses.size()) -
                     path_max_poses_));
        }
        path_pub_->publish(viz_path_);
    }

    // TF odom -> base_footprint
    if (publish_tf_)
    {
        geometry_msgs::msg::TransformStamped tf{};
        tf.header.stamp = stamp;
        tf.header.frame_id = odom_frame_;
        tf.child_frame_id = base_frame_;
        tf.transform.translation.x = output.px;
        tf.transform.translation.y = output.py;
        tf.transform.translation.z = 0.0;
        tf.transform.rotation.z = std::sin(output.theta * 0.5);
        tf.transform.rotation.w = std::cos(output.theta * 0.5);
        tf_broadcaster_->sendTransform(tf);
    }
}

bool MainControlNode::HasFreshSample() const
{
    if (!has_sample_)
    {
        return false;
    }
    if (stale_timeout_s_ <= 0.0)
    {
        return true;
    }
    const double age_s =
        static_cast<double>(NowSteadyNs() - last_sample_ns_) * 1.0e-9;
    return age_s <= stale_timeout_s_;
}

int64_t MainControlNode::NowNs() const
{
    return now().nanoseconds();
}

int64_t MainControlNode::NowSteadyNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

} // namespace mcu_main_control
