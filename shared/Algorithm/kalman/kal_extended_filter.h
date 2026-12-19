/**
* @file kal_extended_filter.h
* @author lyh
* @date 2026-10-30
* @brief 通用扩展卡尔曼滤波 (EKF)
*
* 状态维数 NX 与运动模型 Model 由模板给出; 观测维数 NZ 由 Update() 模板参数给出。
* 一个滤波器实例可以依次接受不同维数的线性观测, 便于拆分传感器更新。
*
* Model 需要提供:
*   using Input = ...;
*   static void Predict(const StateVector&, const Input&, Scalar, StateVector*);
*   static void Jacobian(const StateVector&, const Input&, Scalar, SquareMatrix<NX>*);
*
* 本文件不包含任何具体模型或传感器语义。
*/

#ifndef KAL_EXTENDED_FILTER_H
#define KAL_EXTENDED_FILTER_H

#include <cmath>
#include <limits>

#include <Eigen/Cholesky>

#include "kal_math.h"
#include "kal_nis.h"
#include "kal_types.h"

namespace kalman
{

/**
 * @brief 一次观测更新的结果
 *
 * 无论接受还是拒绝, 都返回新息 r、新息协方差 S = H P- H^T + R、
 * 测量预测协方差 H P- H^T 与 NIS, 供上层做自适应 R 统计和健康监测。
 *
 * nis 与 innovation_covariance 始终按名义 R 计算 (即降权前的值), 便于
 * 上层统计与 R 自适应; applied_noise_scale 才是本拍实际使用的放大系数。
 *
 * 被拒绝或数值异常时, 滤波器内部状态与协方差保持不变。
 */
template <int NZ>
struct UpdateResult
{
    enum class Status
    {
        kAccepted,        // 更新成功, 全权重
        kDownweighted,    // NIS 落在降权带, 放大 R 后更新
        kRejected,        // NIS 超过拒绝门限
        kNumericalError,  // 非有限值或 S 非正定
    };

    Status status = Status::kNumericalError;
    Vector<NZ> innovation = Vector<NZ>::Zero();
    SquareMatrix<NZ> innovation_covariance = SquareMatrix<NZ>::Zero();  // 名义 S
    SquareMatrix<NZ> measurement_prediction_covariance =
        SquareMatrix<NZ>::Zero();                                       // H P- H^T
    Scalar nis = 0;                                                   // 名义 NIS
    Scalar applied_noise_scale = 1;  // 实际 R 放大系数 λ; 1 表示未降权
    int isolated_channels = 0;       // 本拍被当作缺失处理的通道数
};

/**
 * @brief 通用 EKF
 *
 * @tparam NX 状态维数
 * @tparam Model 运动模型策略，需要提供
 *   using Input = ...;
 *   static void Predict(const StateVector& state, const Input& input, Scalar dt, StateVector* predicted);
 *   static void Jacobian(const StateVector& state, const Input& input, Scalar dt, SquareMatrix<NX>* jacobian);
 * 
 * 预测使用非线性模型并沿当前状态线性化; 观测更新是线性的, 维数由
 * Update() 的模板参数 NZ 决定, 因此一个实例可接受多种传感器观测。
 *
 * 所有运算都是固定尺寸, 不产生堆分配; 不使用异常。
 */
template <int NX, typename Model>
class ExtendedKalmanFilter
{
public:
    using StateVector = Vector<NX>;
    using StateCovariance = SquareMatrix<NX>;
    using Input = typename Model::Input;

    ExtendedKalmanFilter()
    {
        Reset(StateVector::Zero(), StateCovariance::Identity());
    }

    void Reset(const StateVector& state, const StateCovariance& covariance)
    {
        state_ = state;
        covariance_ = covariance;
    }

    /**
     * @brief 状态与协方差预测
     *
     * x- = f(x, u, dt)
     * P- = F P F^T + Q
     *
     * @return dt 非法、Q 非有限、预测或雅可比出现非有限值时返回 false,
     *         状态与协方差保持预测前的值
     */
    bool Predict(const Input& input, Scalar dt, const StateCovariance& process_noise)
    {
        if (!(dt > Scalar(0)) || !IsFinite(process_noise))
        {
            return false;
        }

        StateVector predicted;
        Model::Predict(state_, input, dt, &predicted);

        StateCovariance jacobian;
        Model::Jacobian(state_, input, dt, &jacobian);

        if (!IsFinite(predicted) || !IsFinite(jacobian))
        {
            return false;
        }

        StateCovariance next_covariance =
            jacobian * covariance_ * jacobian.transpose() + process_noise;
        Symmetrize(&next_covariance);

        if (!IsFinite(next_covariance))
        {
            return false;
        }

        state_ = predicted;
        covariance_ = next_covariance;
        return true;
    }

    /**
     * @brief 线性观测更新 (二值门限)
     *
     * @param nis_gate 新息门限, NIS 大于该值时拒绝本拍更新
     *
     * 等价于 downweight_threshold == reject_threshold 的三段式门限, 即不降权。
     */
    template <int NZ>
    UpdateResult<NZ> Update(const Vector<NZ>& measurement,
                            const Matrix<NZ, NX>& observation,
                            const SquareMatrix<NZ>& measurement_noise,
                            Scalar nis_gate)
    {
        NisGate gate;
        gate.downweight_threshold = nis_gate;
        gate.reject_threshold = nis_gate;
        gate.max_noise_scale = Scalar(1);
        return Update(measurement, observation, measurement_noise, gate);
    }

    /**
     * @brief 线性观测更新 (三段式门限)
     *
     * @param measurement       观测向量 z
     * @param observation       观测矩阵 H
     * @param measurement_noise 观测噪声协方差 R
     * @param gate              新息门限与降权参数
     *
     * 判定:
     *   NIS <= k0           全权重更新;
     *   k0 < NIS < k1       把 R 放大 λ 倍后更新, λ 使新息协方差下的 NIS 等于 k0,
     *                       即按偏差大小成比例地降低该观测的权重;
     *   NIS >= k1           保留原状态和协方差, 硬拒绝。
     *
     * 数值失败或被拒绝时, 状态与协方差保持不变。
     * 计算顺序: r -> S -> NIS -> 门限/降权 -> K -> 状态 -> Joseph 协方差。
     */
    template <int NZ>
    UpdateResult<NZ> Update(const Vector<NZ>& measurement,
                            const Matrix<NZ, NX>& observation,
                            const SquareMatrix<NZ>& measurement_noise,
                            const NisGate& gate)
    {
        UpdateResult<NZ> result;

        // 新息 r = z - H x-, 以及 S = H P- H^T + R
        result.innovation = measurement - observation * state_;
        result.measurement_prediction_covariance =
            observation * covariance_ * observation.transpose();
        result.innovation_covariance =
            result.measurement_prediction_covariance + measurement_noise;

        if (!IsFinite(result.innovation) || !IsFinite(result.innovation_covariance))
        {
            result.status = UpdateResult<NZ>::Status::kNumericalError;
            result.nis = std::numeric_limits<Scalar>::infinity();
            return result;
        }

        // S 应为对称正定; 用 LDLT 分解, 失败则视为数值错误
        Eigen::LDLT<SquareMatrix<NZ>> nominal_solver(result.innovation_covariance);
        if (nominal_solver.info() != Eigen::Success)
        {
            result.status = UpdateResult<NZ>::Status::kNumericalError;
            result.nis = std::numeric_limits<Scalar>::infinity();
            return result;
        }

        // NIS = r^T S^-1 r (名义 R 下)
        const Vector<NZ> solved = nominal_solver.solve(result.innovation);
        if (nominal_solver.info() != Eigen::Success || !IsFinite(solved))
        {
            result.status = UpdateResult<NZ>::Status::kNumericalError;
            result.nis = std::numeric_limits<Scalar>::infinity();
            return result;
        }
        result.nis = result.innovation.dot(solved);

        // ---- 逐通道粗差隔离 ----
        // 单通道 NIS 超限时只把该通道当成缺失 (R 放大到 max_noise_scale),
        // 其余通道照常参与联合更新. 避免一个通道的瞬态连累全部观测.
        bool downweighted = false;
        SquareMatrix<NZ> effective_noise = measurement_noise;
        int isolated_channels = 0;

        if (gate.channel_reject_threshold > Scalar(0) &&
            gate.max_noise_scale > Scalar(1))
        {
            for (int i = 0; i < NZ; ++i)
            {
                const Scalar variance = result.innovation_covariance(i, i);
                const Scalar channel_nis =
                    variance > Scalar(0)
                        ? result.innovation(i) * result.innovation(i) / variance
                        : std::numeric_limits<Scalar>::infinity();
                if (channel_nis >= gate.channel_reject_threshold)
                {
                    effective_noise(i, i) = measurement_noise(i, i) * gate.max_noise_scale;
                    ++isolated_channels;
                }
            }
        }

        // 所有通道都是粗差: 与硬拒绝等价
        if (isolated_channels >= NZ)
        {
            result.status = UpdateResult<NZ>::Status::kRejected;
            InflateCovarianceOnReject(gate);
            return result;
        }

        result.isolated_channels = isolated_channels;
        if (isolated_channels > 0)
        {
            downweighted = true;
            result.applied_noise_scale = gate.max_noise_scale;
        }

        // ---- 三段式门限 (作用在屏蔽后的有效 R 上) ----
        // 逐通道屏蔽后必须用 effective_noise 重新计算联合 NIS,
        // 否则被屏蔽通道的巨大利息会继续主导判定.
        Scalar joint_nis = result.nis;
        if (isolated_channels > 0)
        {
            const SquareMatrix<NZ> effective_covariance =
                result.measurement_prediction_covariance + effective_noise;
            Eigen::LDLT<SquareMatrix<NZ>> channel_solver(effective_covariance);
            if (channel_solver.info() != Eigen::Success)
            {
                result.status = UpdateResult<NZ>::Status::kNumericalError;
                return result;
            }
            const Vector<NZ> solved_channel = channel_solver.solve(result.innovation);
            if (channel_solver.info() != Eigen::Success || !IsFinite(solved_channel))
            {
                result.status = UpdateResult<NZ>::Status::kNumericalError;
                return result;
            }
            joint_nis = result.innovation.dot(solved_channel);
        }

        if (!(joint_nis <= gate.downweight_threshold))
        {
            // 降权带之外: 上界直接拒绝; 无法放大 R 时也只能拒绝
            if (!(gate.max_noise_scale > Scalar(1)) ||
                (gate.reject_threshold > Scalar(0) &&
                 joint_nis >= gate.reject_threshold))
            {
                result.status = UpdateResult<NZ>::Status::kRejected;
                InflateCovarianceOnReject(gate);
                return result;
            }

            const SquareMatrix<NZ> prediction_covariance =
                result.measurement_prediction_covariance;
            const Vector<NZ> innovation = result.innovation;
            const Scalar target_nis = gate.downweight_threshold;

            // NIS_eff(λ) = r^T (A + λR_eff)^-1 r; 对 λ 单调递减
            const auto effective_nis = [&](Scalar scale) {
                const SquareMatrix<NZ> s = prediction_covariance + effective_noise * scale;
                Eigen::LDLT<SquareMatrix<NZ>> llt(s);
                if (llt.info() != Eigen::Success)
                {
                    return std::numeric_limits<Scalar>::infinity();
                }
                const Vector<NZ> x = llt.solve(innovation);
                if (llt.info() != Eigen::Success || !IsFinite(x))
                {
                    return std::numeric_limits<Scalar>::infinity();
                }
                return innovation.dot(x);
            };

            // 在 log(λ) 上二分, 跨度可达多个数量级; 24 次迭代相对精度优于 1e-6
            Scalar scale = gate.max_noise_scale;
            if (effective_nis(gate.max_noise_scale) <= target_nis)
            {
                Scalar log_low = Scalar(0);
                Scalar log_high = std::log(gate.max_noise_scale);
                for (int i = 0; i < 24; ++i)
                {
                    const Scalar log_mid = Scalar(0.5) * (log_low + log_high);
                    if (effective_nis(std::exp(log_mid)) > target_nis)
                    {
                        log_low = log_mid;
                    }
                    else
                    {
                        log_high = log_mid;
                    }
                }
                scale = std::exp(log_high);
            }

            if (!IsFinite(scale) || !(scale > Scalar(1)))
            {
                // 理论上不可达 (进入本分支时 NIS_eff(1) > k0); 保守地拒绝
                result.status = UpdateResult<NZ>::Status::kRejected;
                InflateCovarianceOnReject(gate);
                return result;
            }

            effective_noise = effective_noise * scale;
            result.applied_noise_scale = scale;
            downweighted = true;
        }

        // 降权时才重新分解; 正常拍复用名义分解
        Eigen::LDLT<SquareMatrix<NZ>> effective_solver;
        const Eigen::LDLT<SquareMatrix<NZ>>* solver = &nominal_solver;
        if (downweighted)
        {
            effective_solver.compute(
                result.measurement_prediction_covariance + effective_noise);
            if (effective_solver.info() != Eigen::Success)
            {
                result.status = UpdateResult<NZ>::Status::kNumericalError;
                return result;
            }
            solver = &effective_solver;
        }

        // K = P H^T S^-1 = (S^-1 (H P))^T, 利用 S 对称。
        // 逐列求解, 避免 Eigen 对矩阵右端项启用可能带堆分配的块求解路径。
        const Matrix<NZ, NX> h_p = observation * covariance_;
        Matrix<NX, NZ> gain;
        for (int column = 0; column < NX; ++column)
        {
            const Vector<NZ> solved_column = solver->solve(h_p.col(column));
            if (solver->info() != Eigen::Success || !IsFinite(solved_column))
            {
                result.status = UpdateResult<NZ>::Status::kNumericalError;
                return result;
            }
            gain.row(column) = solved_column.transpose();
        }

        // 状态修正: x+ = x- + K r
        const StateVector next_state = state_ + gain * result.innovation;

        // Joseph 形式, 保持协方差对称正定:
        // P+ = (I - K H) P- (I - K H)^T + K R K^T
        // 降权时 R 用放大后的 R_eff, 与增益保持自洽
        const StateCovariance identity = StateCovariance::Identity();
        const StateCovariance ikh = identity - gain * observation;
        StateCovariance next_covariance =
            ikh * covariance_ * ikh.transpose() +
            gain * effective_noise * gain.transpose();
        Symmetrize(&next_covariance);

        if (!IsFinite(next_state) || !IsFinite(next_covariance))
        {
            result.status = UpdateResult<NZ>::Status::kNumericalError;
            return result;
        }

        state_ = next_state;
        covariance_ = next_covariance;
        result.status = downweighted ? UpdateResult<NZ>::Status::kDownweighted
                                     : UpdateResult<NZ>::Status::kAccepted;
        return result;
    }

    /**
     * @brief 当前后验状态估计
     */
    const StateVector& State() const { return state_; }

    /**
     * @brief 当前后验协方差
     */
    const StateCovariance& Covariance() const { return covariance_; }

    /**
     * @brief 直接写入状态, 供上层做角度归一化等后处理
     */
    void SetState(const StateVector& state) { state_ = state; }

private:
    /**
     * @brief 硬拒绝时放大协方差, 打破"拒绝 -> P 不涨 -> 继续拒绝"的锁死
     *
     * 只做整体缩放并保持对称正定; 当缩放后最大对角元超过 max_covariance 时
     * 放弃本次膨胀, 避免长时间连续拒绝导致数值爆炸.
     */
    void InflateCovarianceOnReject(const NisGate& gate)
    {
        if (!(gate.covariance_inflation > Scalar(1)))
        {
            return;
        }

        const Scalar max_diagonal = covariance_.diagonal().maxCoeff();
        if (!std::isfinite(max_diagonal) || !(max_diagonal > Scalar(0)))
        {
            return;
        }
        if (max_diagonal * gate.covariance_inflation > gate.max_covariance)
        {
            return;
        }

        covariance_ *= gate.covariance_inflation;
        Symmetrize(&covariance_);
    }

    StateVector state_ = StateVector::Zero();
    StateCovariance covariance_ = StateCovariance::Identity();
};

} // namespace kalman

#endif
