#ifndef INTERACT_INTERACT_H_
#define INTERACT_INTERACT_H_

#include "actuator/actuator.h"
#include "common/types.h"
#include "locator/position/config.h"
#include "locator/position/locator.h"
#include "locator/sensor/encoder.h"
#include "locator/sensor/imu.h"
#include "path_tracker/tracker.h"

namespace interact
{

// 底盘线速度/角速度；输入（编码器测量）与输出（目标）共用
struct Chassis
{
    float linear = 0.0f;   // m/s
    float angular = 0.0f;  // rad/s
};

// 宿主每拍写入的语义输入。
// 编码器纵向速度负责平移；陀螺 Z 轴负责航向（保留零偏，由 locator 估计）。
struct Inputs
{
    Chassis encoder;         // 编码器正运动学结果（BODY 系）
    float gyro_z = 0.0f;     // 陀螺 Z 轴原始角速度 (rad/s, 含零偏)
};

// 对外输出：可直接下发给底盘的目标
struct Outputs
{
    Chassis chassis;
};

struct Config
{
    actuator::Limits actuator;
    float lookahead_distance = 0.5f;  // m
    locator::position::Config locator;
};

/**
 * @brief 平台无关的胶水层：两状态定位 -> path_tracker -> actuator
 *
 * - 航向由陀螺积分（locator 的两状态 KF），不受轮胎滑移影响；
 * - 平移由编码器纵向速度与 KF 航向积分；
 * - 静止时 locator 冻结航向并观测零偏；
 * - 不把轮速 omega 作为航向观测，速度斜坡与限幅由 actuator 完成。
 */
class Interact
{
public:
    Interact();

    // 应用配置并重新初始化定位器/规划器（会中断当前跟踪）
    void SetConfig(const Config& config);

    // 宿主每拍写入最新传感器语义值；内部回调在 Tick 时读取
    void SetInputs(const Inputs& inputs);

    // 底盘目标线速度，转发给执行器。
    // 该值会被记录：路径跑完后自动清零停车，重新 SetPath 时恢复。
    void SetTargetSpeed(float speed);

    // 设置跟踪路径；nullptr 清除。下一拍用最新位姿重新启动跟踪。
    // 传入非空路径时会恢复之前设置的目标线速度。
    // 调用方保证 Path 在使用期间存活且不被修改。
    void SetPath(const common::Path* path);

    // 唯一定时回调：定位 -> path_tracker -> actuator。
    // 建议 1 kHz 调用；若降频，dt 必须等于实际调用周期。
    void Tick(float dt);

    // 输出只能通过 getter 获取
    const Outputs& GetOutputs() const;
    // 当前位姿（odom 系：x 前、y 左、yaw 逆时针为正）
    const common::Pose& GetPose() const;
    bool IsTracking() const;
    // 当前路径是否已跑完（完成后目标线速度会被清零，按减速度斜坡停车）
    bool IsFinished() const;

    // 诊断：只读访问内部两状态定位器
    const locator::position::Locator& GetLocator() const { return locator_; }

private:
    // 绑定给 locator 的读取回调：返回最近一次 SetInputs 写入的值
    static bool ReadEncoder(void* context, locator::sensor::EncoderSample* sample);
    static bool ReadImu(void* context, locator::sensor::ImuSample* sample);

    Inputs inputs_{};
    Outputs output_{};
    locator::sensor::Encoder encoder_;
    locator::sensor::Imu imu_;
    locator::position::Locator locator_;
    path_tracker::Tracker tracker_;
    actuator::Actuator actuator_;
    const common::Path* path_ = nullptr;
    common::Pose pose_{};
    float lookahead_distance_ = 0.5f;
    float target_speed_ = 0.0f;  // 外部最近一次设置的目标线速度
    bool tracking_started_ = false;
};

}  // namespace interact

#endif  // INTERACT_INTERACT_H_
