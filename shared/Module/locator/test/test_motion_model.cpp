/**
* @file test_motion_model.cpp
* @author lyh
* @date 2026-10-30
* @brief 两状态航向模型的预测与雅可比测试
*/

#include <gtest/gtest.h>

#include "locator/position/motion_model.h"

namespace
{

// 按 [theta, gyro_bias] 组装状态
locator::position::StateVector MakeState(kalman::Scalar theta,
                                        kalman::Scalar gyro_bias)
{
    locator::position::StateVector state;
    state << theta, gyro_bias;
    return state;
}

} // namespace

TEST(MotionModel, YawIntegratesGyro)
{
    // gz=1 rad/s, 零偏 0: 0.1 s 后航向前进 0.1 rad
    const locator::position::StateVector state = MakeState(0, 0);
    const locator::position::MotionModel::Input input{1.0f};
    locator::position::StateVector predicted;

    locator::position::MotionModel::Predict(state, input, 0.1f, &predicted);

    EXPECT_NEAR(predicted(locator::position::kTheta), 0.1f, 1.0e-6f);
    EXPECT_NEAR(predicted(locator::position::kGyroBias), 0.0f, 1.0e-6f);
}

TEST(MotionModel, BiasIsSubtractedFromGyro)
{
    // gz=0.5, 零偏 0.2, dt=1 -> 航向前进 0.3 rad
    const locator::position::StateVector state = MakeState(0, 0.2f);
    const locator::position::MotionModel::Input input{0.5f};
    locator::position::StateVector predicted;

    locator::position::MotionModel::Predict(state, input, 1.0f, &predicted);

    EXPECT_NEAR(predicted(locator::position::kTheta), 0.3f, 1.0e-6f);
    EXPECT_NEAR(predicted(locator::position::kGyroBias), 0.2f, 1.0e-6f);
}

TEST(MotionModel, BiasStaysConstant)
{
    const locator::position::StateVector state = MakeState(1.0f, -0.05f);
    const locator::position::MotionModel::Input input{10.0f};
    locator::position::StateVector predicted;

    locator::position::MotionModel::Predict(state, input, 0.2f, &predicted);

    EXPECT_NEAR(predicted(locator::position::kGyroBias), -0.05f, 1.0e-6f);
}

TEST(MotionModel, JacobianMatchesFiniteDifference)
{
    const locator::position::StateVector state = MakeState(0.4f, 0.03f);
    const locator::position::MotionModel::Input input{0.7f};
    const kalman::Scalar dt = 1.0e-3f;
    const kalman::Scalar epsilon = 1.0e-3f;

    kalman::SquareMatrix<locator::position::kStateDim> jacobian;
    locator::position::MotionModel::Jacobian(state, input, dt, &jacobian);

    for (int column = 0; column < locator::position::kStateDim; ++column)
    {
        locator::position::StateVector plus = state;
        locator::position::StateVector minus = state;
        plus(column) += epsilon;
        minus(column) -= epsilon;

        locator::position::StateVector predicted_plus;
        locator::position::StateVector predicted_minus;
        locator::position::MotionModel::Predict(plus, input, dt, &predicted_plus);
        locator::position::MotionModel::Predict(minus, input, dt, &predicted_minus);

        for (int row = 0; row < locator::position::kStateDim; ++row)
        {
            const kalman::Scalar numerical =
                (predicted_plus(row) - predicted_minus(row)) / (2.0f * epsilon);
            EXPECT_NEAR(jacobian(row, column), numerical, 2.0e-3f)
                << "row=" << row << " column=" << column;
        }
    }
}
