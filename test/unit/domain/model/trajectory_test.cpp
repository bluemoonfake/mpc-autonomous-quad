#include <cmath>

#include <gtest/gtest.h>

#include "trajectory/polynomial_curve.hpp"
#include "trajectory/trajectory_generator.hpp"

namespace {

using mpc_controller::mission::TrajectoryCurve;

TrajectoryCurve::Limits limits() {
  return {4.0, 2.0, 3.0, 2.0, 8.0, 4.0};
}

TEST(TrajectoryCurve, ReproducesBoundaryStatesExactly) {
  TrajectoryCurve::State start;
  start.position = {0.0, 0.0, 1.0};
  start.velocity = {0.4, 0.0, 0.0};
  start.acceleration = {0.0, 0.0, 0.0};
  TrajectoryCurve::State end;
  end.position = {2.0, 1.0, 1.5};
  end.velocity = {0.2, 0.1, 0.0};
  end.acceleration = {0.0, 0.0, 0.0};

  const auto curve = TrajectoryCurve::create(start, end, 2.0, limits());
  ASSERT_TRUE(curve.has_value());
  const auto first = curve->sample(0.0);
  const auto last = curve->sample(curve->durationSeconds());
  EXPECT_EQ(first.position, start.position);
  EXPECT_EQ(first.velocity, start.velocity);
  EXPECT_EQ(first.acceleration, start.acceleration);
  EXPECT_EQ(last.position, end.position);
  EXPECT_EQ(last.velocity, end.velocity);
  EXPECT_EQ(last.acceleration, end.acceleration);
}

TEST(TrajectoryCurve, MaintainsC2StateAtSharedKnot) {
  TrajectoryCurve::State start;
  start.position = {0.0, 0.0, 1.0};
  TrajectoryCurve::State knot;
  knot.position = {2.0, 0.5, 1.0};
  knot.velocity = {0.8, 0.3, 0.0};
  knot.acceleration = {0.2, -0.1, 0.0};
  TrajectoryCurve::State end;
  end.position = {4.0, 1.0, 1.0};

  const auto first = TrajectoryCurve::create(start, knot, 2.0, limits());
  const auto second = TrajectoryCurve::create(knot, end, 2.0, limits());
  ASSERT_TRUE(first.has_value());
  ASSERT_TRUE(second.has_value());
  const auto first_end = first->sample(first->durationSeconds());
  const auto second_start = second->sample(0.0);
  EXPECT_EQ(first_end.position, second_start.position);
  EXPECT_EQ(first_end.velocity, second_start.velocity);
  EXPECT_EQ(first_end.acceleration, second_start.acceleration);
}

TEST(TrajectoryCurve, BoundedDerivativesStayWithinLimits) {
  TrajectoryCurve::State start;
  TrajectoryCurve::State end;
  end.position = {3.0, 1.0, 1.5};
  end.velocity = {0.5, 0.2, 0.0};
  const auto curve = TrajectoryCurve::create(start, end, 1.0, limits());
  ASSERT_TRUE(curve.has_value());
  EXPECT_TRUE(curve->withinLimits());

  for (int sample_index = 0; sample_index <= 100; ++sample_index) {
    const auto sample =
      curve->sample(curve->durationSeconds() * static_cast<double>(sample_index) / 100.0);
    EXPECT_LE(
      std::hypot(sample.velocity[0], sample.velocity[1]), limits().max_speed_xy_m_s + 1.0e-9
    );
    EXPECT_LE(std::abs(sample.velocity[2]), limits().max_speed_z_m_s + 1.0e-9);
    EXPECT_LE(
      std::hypot(sample.acceleration[0], sample.acceleration[1]),
      limits().max_acceleration_xy_m_s2 + 1.0e-9
    );
    EXPECT_LE(std::abs(sample.acceleration[2]), limits().max_acceleration_z_m_s2 + 1.0e-9);
    EXPECT_LE(std::hypot(sample.jerk[0], sample.jerk[1]), limits().max_jerk_xy_m_s3 + 1.0e-9);
    EXPECT_LE(std::abs(sample.jerk[2]), limits().max_jerk_z_m_s3 + 1.0e-9);
  }
}

}  // namespace
