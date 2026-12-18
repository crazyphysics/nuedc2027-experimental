/**
 * @file alg_regular.cpp
 * @author lyh
 * @version 1.0
 * @date 2026-04-27
 *
 */
#include "alg_regular.h"

#if defined(ARM_MATH_CM3) || defined(ARM_MATH_CM4) || defined(ARM_MATH_CM7)
#include "arm_math.h"
#else
#include <math.h>
#endif


// #if defined(ARM_MATH_CM3) || defined(ARM_MATH_CM4) || defined(ARM_MATH_CM7)
//     #define exp(x)      arm_exponent_f32(x)
// #endif


/**
 * @brief 插值规划器构造
 * 
 * @param start 起始值
 * @param end 终止值
 * @param step 总步数
 * @param type 平滑类型
 */
void Class_Regular::Init(float start, float end, uint32_t step, Enum_Regular_Smooth_Type type)
{
    Start = start, End = end, Total_Step = step, Smooth_Type = type;
}

/**
 * @brief 重置规划器, 不改变基本参数
 * 
 */
void Class_Regular::Reset(void)
{
    Now_Step = 0;
    Now_Output = Start;
    Prev_Output = Start;
}


/**
 * @brief 重置规划器, 变更基本参数
 * 
 * @param start 起始值
 * @param end 终止值
 * @param step 总步数
 * @param type 平滑类型
 */
void Class_Regular::Reset(float start, float end, uint32_t step, Enum_Regular_Smooth_Type type)
{
    Start = start;
    End = end;
    Total_Step = step;
    Smooth_Type = type;
    Reset();
}


/**
 * @brief 插值更新
 * 
 * @return float 更新后的插值
 */
float Class_Regular::Update(void)
{
    // 已完成全部步数，保持终点输出
    if (Now_Step >= Total_Step)
    {
        return Now_Output;
    }

    Prev_Output = Now_Output;

    // 计算进度 0<=t<= 1
    float t = (Total_Step > 0) ? static_cast<float>(Now_Step + 1) / Total_Step : 1.0f;

    switch (Smooth_Type)
    {
    case Regular_Smooth_Type_SIGMOID:
    {
        // Sigmoid_K 控制中间段陡峭程度，越大越陡，默认 12
        float sigmoid_t = 1.0f / (1.0f + exp(-Sigmoid_Power * (t - 0.5f)));
        Now_Output = Start + (End - Start) * sigmoid_t;
    }
    break;

    case Regular_Smooth_Type_CUBIC:
    {
        // 使用 power 参数控制曲线胖瘦，起始和终点导数均为 0
        float t_pow = pow(t, Cubic_Power);
        float t_cubic = t_pow / (t_pow + pow(1.0f - t, Cubic_Power));
        Now_Output = Start + (End - Start) * t_cubic;
    }
    break;

    case Regular_Smooth_Type_LINEAR:
    default:
        Now_Output = Start + (End - Start) * t;
        break;
    }

    Now_Step++;
    return Now_Output;
}
