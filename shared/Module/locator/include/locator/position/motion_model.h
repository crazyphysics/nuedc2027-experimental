/**
* @file motion_model.h
* @author lyh
* @date 2026-10-30
* @brief 两状态航向模型: theta 由陀螺输入积分, bias 保持
*
* 状态: [theta, gyro_bias]
* 输入: gyro_z (含零偏的原始陀螺读数)
*
* 只在“运动”模式下使用本模型; 静止模式下定位器不调用 Predict。
*/

#ifndef LOCATOR_POSITION_MOTION_MODEL_H_
#define LOCATOR_POSITION_MOTION_MODEL_H_

#include "kal_types.h"
#include "locator/position/types.h"

namespace locator::position
{

struct MotionModel
{
    /**
     * @brief 预测输入: 本拍的陀螺 Z 轴原始读数 (rad/s)
     */
    struct Input
    {
        kalman::Scalar gyro_z = 0;
    };

    /**
     * @brief 状态预测 (零阶保持)
     *
     *   theta' = theta + (gyro_z - bias) * dt
     *   bias'  = bias
     *
     * 不在此处归一化 theta, 由定位器在更新后统一处理。
     */
    static void Predict(const StateVector& state,
                        const Input& input,
                        kalman::Scalar dt,
                        StateVector* predicted);

    /**
     * @brief 预测函数对状态的雅可比 A (在当前状态处求值)
     *
     *   A = [ 1  -dt ]
     *       [ 0   1  ]
     *
     * 此处的表达式必须与 Predict() 保持一致。
     */
    static void Jacobian(const StateVector& state,
                         const Input& input,
                         kalman::Scalar dt,
                         kalman::SquareMatrix<kStateDim>* jacobian);
};

} // namespace locator::position

#endif
