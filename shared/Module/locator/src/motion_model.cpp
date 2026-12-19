/**
* @file motion_model.cpp
* @author lyh
* @date 2026-10-30
* @brief 两状态航向模型实现
*/

#include "locator/position/motion_model.h"

namespace locator::position
{

void MotionModel::Predict(const StateVector& state,
                          const Input& input,
                          kalman::Scalar dt,
                          StateVector* predicted)
{
    if (predicted == nullptr)
    {
        return;
    }

    StateVector next = state;
    next(kTheta) = state(kTheta) + (input.gyro_z - state(kGyroBias)) * dt;
    // 零偏在运动模式下保持常值
    *predicted = next;
}

void MotionModel::Jacobian(const StateVector& state,
                           const Input& input,
                           kalman::Scalar dt,
                           kalman::SquareMatrix<kStateDim>* jacobian)
{
    if (jacobian == nullptr)
    {
        return;
    }

    // 雅可比与状态、输入无关
    (void)state;
    (void)input;

    kalman::SquareMatrix<kStateDim>& a = *jacobian;
    a.setIdentity();
    a(kTheta, kGyroBias) = -dt;
}

} // namespace locator::position
