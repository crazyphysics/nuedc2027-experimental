/**
 * @file    alg_math.h
 * @author  lyh
 * @date    2026-11-28
 * @brief   通用数学工具
 */
#ifndef ALG_MATH_H
#define ALG_MATH_H

namespace alg
{

// 将 value 原地限制在 [min_value, max_value] 内
// 调用者需保证 min_value <= max_value
template <typename T>
void MathClamp(T &value, T min_value, T max_value)
{
    if (value < min_value)
    {
        value = min_value;
    }
    else if (value > max_value)
    {
        value = max_value;
    }
}

} // namespace alg

#endif // ALG_MATH_H
