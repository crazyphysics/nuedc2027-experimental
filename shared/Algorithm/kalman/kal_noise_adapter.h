/**
* @file kal_noise_adapter.h
* @author lyh
* @date 2026-10-30
* @brief 基于新息协方差匹配的观测噪声 R 自适应器
*
* 对每个观测通道维护新息滑窗, 用二阶原点矩做协方差匹配:
*   R_est_i = E[r_i^2] - (H P- H^T)_ii
* 再做指数平滑与上下限钳位。
*
* 这里刻意**不去均值**: 持续偏差（模型误差/轮胎滑移）在去均值后会被误判成
* "没有波动", R_est 变成负数并锁死在下限, 随后滤波器过度信任该通道,
* 把其它正常观测全部拒掉。用二阶矩会让偏差把 R 推大（保守方向）。
*
* 本文件只负责数学统计, 不读取传感器, 不依赖具体模型。
*/

#ifndef KAL_NOISE_ADAPTER_H
#define KAL_NOISE_ADAPTER_H

#include <limits>

#include "kal_math.h"
#include "kal_sliding_window.h"
#include "kal_types.h"

namespace kalman
{

/**
 * @brief NZ 维观测的 R 自适应器
 *
 * 维护每条观测通道的新息滑窗; 窗口满后用
 *   R_est = E[r^2] - H P- H^T
 * 估计噪声, 再以 alpha 做指数平滑并限制在 [R_min, R_max]。
 *
 * 只更新 R 的对角元, 与第一版"R 为对角阵"的假设一致。
 */
template <int NZ, int Length>
class InnovationNoiseAdapter
{
public:
    InnovationNoiseAdapter()
    {
        Reset(SquareMatrix<NZ>::Identity(),
              Vector<NZ>::Zero(),
              Vector<NZ>::Constant(std::numeric_limits<Scalar>::max()),
              Scalar(0));
    }

    /**
     * @brief 初始化自适应器
     *
     * @param initial_noise 初始 R, 仅取对角元
     * @param noise_min     各通道 R 下限
     * @param noise_max     各通道 R 上限
     * @param alpha         指数平滑系数, (0, 1]
     */
    void Reset(const SquareMatrix<NZ>& initial_noise,
               const Vector<NZ>& noise_min,
               const Vector<NZ>& noise_max,
               Scalar alpha)
    {
        window_.Reset();
        noise_.setZero();
        for (int i = 0; i < NZ; ++i)
        {
            noise_(i, i) = initial_noise(i, i);
        }
        noise_min_ = noise_min;
        noise_max_ = noise_max;
        alpha_ = alpha;
    }

    /**
     * @brief 记录一次被接受的新息并更新 R
     *
     * 窗口未满时只积累, 不改变 R; 被 NIS 拒绝的新息不应传入本函数。
     *
     * @param innovation 新息 r
     * @param measurement_prediction_covariance H P- H^T
     */
    void Observe(const Vector<NZ>& innovation,
                 const SquareMatrix<NZ>& measurement_prediction_covariance)
    {
        window_.Push(innovation);

        // 窗口未满时只积累样本; alpha 为 0 表示关闭自适应
        if (!window_.IsFull() || !(alpha_ > Scalar(0)))
        {
            return;
        }

        // 逐通道做协方差匹配: 新息的二阶矩中扣除预测不确定性, 剩余部分视为观测噪声
        const Vector<NZ>& mean_square = window_.MeanSquare();
        for (int i = 0; i < NZ; ++i)
        {
            Scalar target = mean_square[i] - measurement_prediction_covariance(i, i);
            target = Clamp(target, noise_min_[i], noise_max_[i]);

            const Scalar next =
                (Scalar(1) - alpha_) * noise_(i, i) + alpha_ * target;
            noise_(i, i) = Clamp(next, noise_min_[i], noise_max_[i]);
        }
    }

    const SquareMatrix<NZ>& Noise() const { return noise_; }

    const SlidingWindowVariance<NZ, Length>& Window() const { return window_; }

private:
    SlidingWindowVariance<NZ, Length> window_{};
    SquareMatrix<NZ> noise_ = SquareMatrix<NZ>::Zero();
    Vector<NZ> noise_min_ = Vector<NZ>::Zero();
    Vector<NZ> noise_max_ = Vector<NZ>::Zero();
    Scalar alpha_ = 0;
};

} // namespace kalman

#endif
