/**
 * @file alg_regular.h
 * @author lyh
 * @version 1.0
 * @date 2026-04-27
 *
 */
#ifndef ALG_REGULAR_H
#define ALG_REGULAR_H

#include <cstdint>


/**
 * @brief 插值规划器平滑类型
 * 
 */
enum Enum_Regular_Smooth_Type
{
    Regular_Smooth_Type_SIGMOID,
    Regular_Smooth_Type_CUBIC,
    Regular_Smooth_Type_LINEAR,
};

/**
 * @brief 插值规划器类
 * 
 */
class Class_Regular
{
public:
    
    /**
     * @brief 插值规划器构造
     * 
     * @param start 起始值
     * @param end 终止值
     * @param step 总步数
     * @param type 平滑类型
     */
    void Init(float start, float end, uint32_t step, Enum_Regular_Smooth_Type type=Regular_Smooth_Type_LINEAR);

    /**
     * @brief 重置规划器, 不改变基本参数
     * 
     */
    void Reset(void);

    /**
     * @brief 重置规划器, 变更基本参数
     * 
     * @param start 起始值
     * @param end 终止值
     * @param step 总步数
     * @param type 平滑类型
     */
    void Reset(float start, float end, uint32_t step, Enum_Regular_Smooth_Type type=Regular_Smooth_Type_LINEAR);

    /**
     * @brief 插值更新
     * 
     * @return float 更新后的插值
     */
    float Update(void);

    inline void Set_Cubic_Power(float cubic_power) { Cubic_Power = cubic_power; }
    inline void Set_Sigmoid_Power(float sigmoid_power) { Sigmoid_Power = sigmoid_power; }

    inline uint32_t Get_Now_Step(void)   { return Now_Step; }
    inline float    Get_Now_Output(void) { return Now_Output; }
    inline float    Get_Delta_Output(void)   { return Now_Output - Prev_Output; }

protected:

    Enum_Regular_Smooth_Type Smooth_Type = Regular_Smooth_Type_LINEAR;

    float Start = 0;
    uint32_t Now_Step = 0;
    uint32_t Total_Step = 1;
    float End = 0;

    float Now_Output = 0;
    float Prev_Output = 0;

    float Cubic_Power = 3;
    float Sigmoid_Power = 12;
};

#endif /* ALG_REGULAR_H */