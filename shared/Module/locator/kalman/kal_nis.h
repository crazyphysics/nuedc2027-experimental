/**
* @file kal_nis.h
* @author lyh
* @date 2026-10-30
* @brief NIS 门限与 Q 缩放系数
*
* 纯标量运算, 不依赖具体模型。
*/

#ifndef KAL_NIS_H
#define KAL_NIS_H

#include <cmath>

#include "kal_math.h"
#include "kal_types.h"

namespace kalman
{

/**
 * @brief NIS 门限参数 (三段式)
 *
 * 判定规则:
 *   NIS <= downweight_threshold            -> 全权重更新
 *   downweight_threshold < NIS < reject_threshold -> 放大 R 后降权更新
 *   NIS >= reject_threshold                -> 硬拒绝, 状态保持不变
 *
 * 阈值一般取卡方分布分位数, 例如 3 维观测的 chi2(3, 0.95) ≈ 7.815、
 * chi2(3, 0.99) ≈ 11.345。downweight_threshold == reject_threshold 时中间
 * 区间为空, 退化为原来的二值门限; max_noise_scale == 1 时同样不降权。
 */
struct NisGate
{
    Scalar downweight_threshold = 0;  // k0: 超过开始降权
    Scalar reject_threshold = 0;      // k1: 超过硬拒绝
    Scalar max_noise_scale = 1;       // λ 上限

    // 逐通道粗差隔离门限: 单通道 NIS 超过该值时, 把该通道当作缺失
    // (其 R 放大到 max_noise_scale), 其余通道照常参与联合更新。
    // 0 表示关闭逐通道隔离, 退回原来的联合 NIS 判定。
    // 注意: 只有 max_noise_scale > 1 时才生效。
    Scalar channel_reject_threshold = 0;

    // 硬拒绝时协方差膨胀倍数与膨胀后对角元上限。
    // 用于打破"观测被拒 -> P 不增长 -> 继续被拒"的锁死; 1 表示关闭。
    Scalar covariance_inflation = 1;
    Scalar max_covariance = 1e6f;
};

/**
 * @brief 由 NIS 计算 Q 缩放系数 gamma = clamp(NIS / dof, min, max)
 *
 * 模型和噪声假设正确时 E[NIS] ≈ dof, 因此用 NIS/dof 衡量模型一致性。
 * NIS 非有限或 dof 非法时返回上限。
 *
 * 注意: 该系数默认不参与滤波, 避免 Q 与 R 同时跟随同一指标互相补偿。
 */
inline Scalar NisScale(Scalar nis, int dof, Scalar scale_min, Scalar scale_max)
{
    if (!(dof > 0) || !std::isfinite(nis))
    {
        return scale_max;
    }
    return Clamp(nis / Scalar(dof), scale_min, scale_max);
}

} // namespace kalman

#endif
