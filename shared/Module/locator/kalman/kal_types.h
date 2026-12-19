/**
* @file kal_types.h
* @author lyh
* @date 2026-10-30
* @brief 卡尔曼数学层的标量类型与固定尺寸矩阵别名
*
* 只依赖 Eigen 和 C++ 标准库。
* 所有矩阵均为编译期固定尺寸，禁止使用动态尺寸类型。
*/

#ifndef KAL_TYPES_H
#define KAL_TYPES_H

#include <Eigen/Core>

namespace kalman
{

// 全局标量类型: 默认 float, 面向 MCU; 需要更高精度时可统一改为 double
using Scalar = float;

// 固定长度列向量, N 为行数
template <int N>
using Vector = Eigen::Matrix<Scalar, N, 1>;

// 固定尺寸矩阵, Rows x Cols 在编译期确定
template <int Rows, int Cols>
using Matrix = Eigen::Matrix<Scalar, Rows, Cols>;

// 固定尺寸方阵, 用于协方差、雅可比、观测噪声等
template <int N>
using SquareMatrix = Eigen::Matrix<Scalar, N, N>;

} // namespace kalman

#endif
