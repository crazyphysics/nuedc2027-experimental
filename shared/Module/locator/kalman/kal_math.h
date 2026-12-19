/**
* @file kal_math.h
* @author lyh
* @date 2026-10-30
* @brief 卡尔曼层通用数学工具
*
* 仅包含与具体模型无关的标量/矩阵运算, 不涉及任何传感器语义。
*/

#ifndef KAL_MATH_H
#define KAL_MATH_H

#include <cmath>
#include <limits>

#include <Eigen/Cholesky>

#include "kal_types.h"

namespace kalman
{

/**
 * @brief 将标量限制在 [lower, upper] 区间 (闭区间)
 */
inline Scalar Clamp(Scalar value, Scalar lower, Scalar upper)
{
    if (value < lower)
    {
        return lower;
    }
    if (value > upper)
    {
        return upper;
    }
    return value;
}

/**
 * @brief 将角度归一化到 [-pi, pi)
 *
 * 用 fmod 先把角度折回一个 2*pi 周期内, 因此对任意大的输入也成立。
 * 非有限值原样返回, 由调用方的有限性检查处理。
 */
inline Scalar WrapPi(Scalar angle)
{
    if (!std::isfinite(angle))
    {
        return angle;
    }

    const Scalar kTwoPi = Scalar(6.283185307179586476925286766559);
    const Scalar kPi = Scalar(3.141592653589793238462643383279);
    Scalar wrapped = std::fmod(angle + kPi, kTwoPi);
    if (wrapped < Scalar(0))
    {
        wrapped += kTwoPi;
    }
    return wrapped - kPi;
}

/**
 * @brief 将方阵强制对称化: A <- (A + A^T) / 2
 *
 * 用于抑制浮点运算造成的协方差非对称误差, 避免特征值缓慢变负。
 */
template <int N>
inline void Symmetrize(SquareMatrix<N>* matrix)
{
    if (matrix == nullptr)
    {
        return;
    }
    SquareMatrix<N>& value = *matrix;
    value = Scalar(0.5) * (value + value.transpose());
}

/**
 * @brief 判断任意固定尺寸 Eigen 矩阵/向量是否全部为有限值
 */
template <typename Derived>
inline bool IsFinite(const Eigen::MatrixBase<Derived>& value)
{
    return value.allFinite();
}

/**
 * @brief 判断标量是否为有限值
 */
inline bool IsFinite(Scalar value)
{
    return std::isfinite(value);
}

/**
 * @brief 计算归一化新息平方 NIS = r^T S^-1 r
 *
 * 用 LDLT 求解 S * x = r, 再取 r^T x, 不显式求逆。
 * 求解失败或非有限值时返回 +inf, 调用方据此拒绝更新。
 */
template <int N>
inline Scalar ComputeNis(const Vector<N>& innovation, const SquareMatrix<N>& covariance)
{
    if (!IsFinite(innovation) || !IsFinite(covariance))
    {
        return std::numeric_limits<Scalar>::infinity();
    }

    Eigen::LDLT<SquareMatrix<N>> solver(covariance);
    if (solver.info() != Eigen::Success)
    {
        return std::numeric_limits<Scalar>::infinity();
    }

    const Vector<N> solved = solver.solve(innovation);
    if (solver.info() != Eigen::Success || !IsFinite(solved))
    {
        return std::numeric_limits<Scalar>::infinity();
    }

    return innovation.dot(solved);
}

} // namespace kalman

#endif
