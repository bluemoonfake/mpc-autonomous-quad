#include "model/linear_model.hpp"

#include <gtest/gtest.h>

TEST(LinearModel, DiscretizesConstantJerkExactly) {
  constexpr double kDtSeconds = 0.2;
  const auto A = uav_mpc::model::stateTransition(kDtSeconds);
  const auto B = uav_mpc::model::inputTransition(kDtSeconds);

  uav_mpc::StateVector state = uav_mpc::StateVector::Zero();
  state(0) = 1.0;
  state(3) = 2.0;
  state(6) = 3.0;
  uav_mpc::InputVector jerk = uav_mpc::InputVector::Zero();
  jerk(0) = 4.0;

  const uav_mpc::StateVector next = A * state + B * jerk;
  EXPECT_NEAR(
    next(0),
    1.0 + 2.0 * kDtSeconds + 0.5 * 3.0 * kDtSeconds * kDtSeconds +
      4.0 * kDtSeconds * kDtSeconds * kDtSeconds / 6.0,
    1.0e-12
  );
  EXPECT_NEAR(next(3), 2.0 + 3.0 * kDtSeconds + 0.5 * 4.0 * kDtSeconds * kDtSeconds, 1.0e-12);
  EXPECT_NEAR(next(6), 3.0 + 4.0 * kDtSeconds, 1.0e-12);
}

TEST(LinearModel, LeavesAxesDecoupled) {
  const auto A = uav_mpc::model::stateTransition(0.1);
  const auto B = uav_mpc::model::inputTransition(0.1);
  EXPECT_DOUBLE_EQ(A(0, 4), 0.0);
  EXPECT_DOUBLE_EQ(A(3, 8), 0.0);
  EXPECT_DOUBLE_EQ(B(0, 1), 0.0);
  EXPECT_DOUBLE_EQ(B(7, 0), 0.0);
}
