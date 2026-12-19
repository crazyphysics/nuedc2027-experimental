/**
* @file kal_sliding_window.h
* @author lyh
* @date 2026-10-30
* @brief 固定长度滑窗均值与无偏方差
*
* 内部使用纯标量数组存储, 避免固定尺寸 Eigen 类型在 std::array 中的对齐问题。
* 长度为编译期常量, 不产生任何动态分配。
*/

#ifndef KAL_SLIDING_WINDOW_H
#define KAL_SLIDING_WINDOW_H

#include <array>

#include "kal_types.h"

namespace kalman
{

/**
 * @brief Dim 维、长度固定为 Length 的环形滑窗统计
 * 
 * @tparam Dim 向量维度
 * @tparam Length 窗口长度
 *
 * 维护 sum 与 sum_square, 每次 Push 只做 O(Dim) 的增量更新;
 * 窗口满后覆盖最旧样本。方差使用无偏估计 (分母 n-1)。
 *
 * 注意: 所有状态都是定长数组/固定尺寸向量, Push 不会分配内存。
 */
template <int Dim, int Length>
class SlidingWindowVariance
{
public:
    static_assert(Dim > 0, "Dim must be positive");
    static_assert(Length > 1, "Length must be greater than 1");

    SlidingWindowVariance()
    {
        Reset();
    }

    /**
     * @brief 清空窗口
     */
    void Reset()
    {
        for (int i = 0; i < Dim; ++i)
        {
            sum_[i] = Scalar(0);
            sum_square_[i] = Scalar(0);
        }
        for (int n = 0; n < Length; ++n)
        {
            for (int i = 0; i < Dim; ++i)
            {
                buffer_[n][i] = Scalar(0);
            }
        }
        head_ = 0;
        size_ = 0;
        mean_.setZero();
        variance_.setZero();
        mean_square_.setZero();
    }

    /**
     * @brief 压入一个样本, 窗口满后自动覆盖最旧样本
     *
     * head_ 始终指向最旧样本; 窗口未满时只增加计数, 不做淘汰。
     */
    void Push(const Vector<Dim>& sample)
    {
        if (size_ < Length)
        {
            ++size_;
        }
        else
        {
            // 窗口已满: 先把将被覆盖的最旧样本从累计和中扣除
            for (int i = 0; i < Dim; ++i)
            {
                const Scalar old_value = buffer_[head_][i];
                sum_[i] -= old_value;
                sum_square_[i] -= old_value * old_value;
            }
        }

        for (int i = 0; i < Dim; ++i)
        {
            const Scalar value = sample[i];
            buffer_[head_][i] = value;
            sum_[i] += value;
            sum_square_[i] += value * value;
        }

        head_ = (head_ + 1) % Length;
        Recompute();
    }

    bool IsFull() const { return size_ >= Length; }

    int Size() const { return size_; }

    const Vector<Dim>& Mean() const { return mean_; }

    /**
     * @brief 无偏样本方差 (分母 n-1); 样本数小于 2 时为零
     */
    const Vector<Dim>& Variance() const { return variance_; }

    /**
     * @brief 二阶原点矩 E[x^2] = sum_square / n
     *
     * 协方差匹配应使用这个量而不是去均值方差:
     * 当新息存在持续偏差时, 去均值方差会接近零, 导致 R 被错误地判成很小;
     * 二阶矩会保留偏差的能量, 使 R 变大 (保守方向).
     */
    const Vector<Dim>& MeanSquare() const { return mean_square_; }

private:
    /**
     * @brief 由累计和刷新均值与方差
     *
     * 方差公式: (sum_square - sum^2 / n) / (n - 1)。
     * 浮点抵消可能产生极小负值, 这里钳到 0。
     */
    void Recompute()
    {
        if (size_ <= 0)
        {
            mean_.setZero();
            variance_.setZero();
            mean_square_.setZero();
            return;
        }

        const Scalar inv_count = Scalar(1) / Scalar(size_);
        for (int i = 0; i < Dim; ++i)
        {
            mean_[i] = sum_[i] * inv_count;
            Scalar square = sum_square_[i] * inv_count;
            if (square < Scalar(0))
            {
                square = Scalar(0);
            }
            mean_square_[i] = square;
        }

        if (size_ < 2)
        {
            variance_.setZero();
            return;
        }

        const Scalar inv_denominator = Scalar(1) / Scalar(size_ - 1);
        for (int i = 0; i < Dim; ++i)
        {
            Scalar value =
                (sum_square_[i] - sum_[i] * sum_[i] * inv_count) * inv_denominator;
            if (value < Scalar(0))
            {
                value = Scalar(0);
            }
            variance_[i] = value;
        }
    }

    std::array<std::array<Scalar, Dim>, Length> buffer_{};
    std::array<Scalar, Dim> sum_{};
    std::array<Scalar, Dim> sum_square_{};
    int head_ = 0;
    int size_ = 0;
    Vector<Dim> mean_ = Vector<Dim>::Zero();
    Vector<Dim> variance_ = Vector<Dim>::Zero();
    Vector<Dim> mean_square_ = Vector<Dim>::Zero();
};

} // namespace kalman

#endif
