#ifndef ALG_PID_H
#define ALG_PID_H

#include <cmath>

namespace alg
{
/**
 * @brief PID 参数
 */
struct PidParameters
{
    float k_p = 0.0f;
    float k_i = 0.0f;
    float k_d = 0.0f;
    float k_f = 0.0f;

    float out_max = 0.0f;            // 输出限幅
    float i_out_max = 0.0f;          // 积分限幅
    float d_t = 0.001f;              // 采样周期，s
    float dead_zone = 0.0f;          // 误差死区[0, dead_zone)内按 0 处理

    float i_variable_speed_a = 0.0f; // 变速积分下限
    float i_variable_speed_b = 0.0f; // 变速积分上限
    float i_separate_threshold = 0.0f; // 积分分离阈值，<=0 表示不分离

    bool d_first = true;             // true: 微分先行（对测量值微分）
};

/**
 * @brief 位置式 PID
 */
class Pid
{
public:
    void Init(float k_p, float k_i, float k_d, float k_f,
                float out_max = 0, float i_out_max = 0, float d_t = 0.01f,
                float dead_zone = 0, float i_variable_speed_a = 0,
                float i_variable_speed_b = 0, float i_separate_threshold = 0,
                bool d_first = 0)
    {
        k_p_ = k_p;
        k_i_ = k_i;
        k_d_ = k_d;
        k_f_ = k_f;
        i_out_max_ = i_out_max;
        out_max_ = out_max;
        d_t_ = (d_t > 0.0f) ? d_t : 0.001f;
        dead_zone_ = dead_zone;
        i_variable_speed_a_ = i_variable_speed_a;
        i_variable_speed_b_ = i_variable_speed_b;
        i_separate_threshold_ = i_separate_threshold;
        d_first_ = d_first;

        target_ = 0.0f;
        now_ = 0.0f;
        integral_ = 0.0f;
        out_ = 0.0f;
        pre_error_ = 0.0f;
        pre_now_ = 0.0f;
    }

    void Init(const PidParameters& param)
    {
        SetParameters(param);

        target_ = 0.0f;
        now_ = 0.0f;
        integral_ = 0.0f;
        out_ = 0.0f;
        pre_error_ = 0.0f;
        pre_now_ = 0.0f;
    }

    /**
     * @brief 只更新 PID 参数, 不清空积分与运行时状态
     * @param param 新的 PID 参数
     */
    void SetParameters(const PidParameters& param)
    {
        k_p_ = param.k_p;
        k_i_ = param.k_i;
        k_d_ = param.k_d;
        k_f_ = param.k_f;
        out_max_ = param.out_max;
        i_out_max_ = param.i_out_max;
        d_t_ = (param.d_t > 0.0f) ? param.d_t : 0.001f;
        dead_zone_ = param.dead_zone;
        i_variable_speed_a_ = param.i_variable_speed_a;
        i_variable_speed_b_ = param.i_variable_speed_b;
        i_separate_threshold_ = param.i_separate_threshold;
        d_first_ = param.d_first;
    }

    void SetTarget(float target)
    {
        target_ = target;
    }

    void SetNow(float now)
    {
        now_ = now;
    }

    void SetIntegralError(float integral_error)
    {
        integral_ = integral_error;
    }

    float GetOut() const
    {
        return out_;
    }

    /* 清空运行时状态, 保留参数与限幅设置 */
    void Reset()
    {
        target_ = 0.0f;
        now_ = 0.0f;
        integral_ = 0.0f;
        out_ = 0.0f;
        pre_error_ = 0.0f;
        pre_now_ = 0.0f;
    }

    void TimerCalculateCallback(float dt = 0)
    {
        float error = target_ - now_;

        if(dt > 0) 
        {
            d_t_ = dt;
        }

        if (fabsf(error) < dead_zone_)
        {
            error = 0.0f;
        }

        /* 变速积分：误差越大，积分权重越小 */
        float i_speed = 1.0f;
        if (i_variable_speed_b_ > i_variable_speed_a_)
        {
            float abs_error = fabsf(error);
            if (abs_error >= i_variable_speed_b_)
            {
                i_speed = 0.0f;
            }
            else if (abs_error > i_variable_speed_a_)
            {
                i_speed = (i_variable_speed_b_ - abs_error) /
                            (i_variable_speed_b_ - i_variable_speed_a_);
            }
        }

        /* 积分分离：误差超过阈值时暂停积分；ki 为 0 时不积分 */
        bool integrate = (i_separate_threshold_ <= 0.0f) ||
                            (fabsf(error) < i_separate_threshold_);
        if (k_i_ != 0.0f && integrate)
        {
            integral_ += k_i_ * error * d_t_ * i_speed;

            /* i_out_max 为 0 表示不限制积分 */
            if (i_out_max_ > 0.0f)
            {
                if (integral_ > i_out_max_)
                {
                    integral_ = i_out_max_;
                }
                else if (integral_ < -i_out_max_)
                {
                    integral_ = -i_out_max_;
                }
            }
        }

        float derivative;
        if (d_first_)
        {
            derivative = -k_d_ * (now_ - pre_now_) / d_t_;
        }
        else
        {
            derivative = k_d_ * (error - pre_error_) / d_t_;
        }

        out_ = k_p_ * error + integral_ + derivative + k_f_ * target_;

        /* out_max 为 0 表示不限制输出 */
        if (out_max_ > 0.0f)
        {
            if (out_ > out_max_)
            {
                out_ = out_max_;
            }
            else if (out_ < -out_max_)
            {
                out_ = -out_max_;
            }
        }

        pre_error_ = error;
        pre_now_ = now_;
    }

private:
    float k_p_ = 0.0f;
    float k_i_ = 0.0f;
    float k_d_ = 0.0f;
    float k_f_ = 0.0f;

    float i_out_max_ = 0.0f;
    float out_max_ = 0.0f;
    float d_t_ = 0.001f;
    float dead_zone_ = 0.0f;

    float i_variable_speed_a_ = 0.0f;
    float i_variable_speed_b_ = 0.0f;
    float i_separate_threshold_ = 0.0f;

    bool d_first_ = true;

    float target_ = 0.0f;
    float now_ = 0.0f;
    float integral_ = 0.0f;
    float out_ = 0.0f;
    float pre_error_ = 0.0f;
    float pre_now_ = 0.0f;
};

}

#endif
