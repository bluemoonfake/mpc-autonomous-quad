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

TEST(TrajectoryCurve, AcceleratesCruisesAt18AndBrakesWithinExistingLimits) {
  TrajectoryCurve::State start;
  TrajectoryCurve::State end;
  end.position = {100.0, 0.0, 0.0};
  const TrajectoryCurve::Limits envelope{18.0, 2.5, 6.0, 6.0, 6.0, 6.0};
  const auto curve = TrajectoryCurve::create(start, end, 100.0 / 18.0, envelope);
  ASSERT_TRUE(curve);
  EXPECT_TRUE(curve->withinLimits());
  // With a=6, j=6, each ramp lasts 4 s and covers 36 m.
  // The remaining 28 m must be traversed at 18 m/s.
  const double duration = 8.0 + 28.0 / 18.0;
  EXPECT_NEAR(curve->durationSeconds(), duration, 1e-12);
  for (const double time : {4.0, 4.5, 5.0, 4.0 + 28.0 / 18.0}) {
    const auto point = curve->sample(time);
    EXPECT_NEAR(point.velocity[0], 18.0, 1e-12);
    EXPECT_NEAR(point.position[0], 36.0 + 18.0 * (time - 4.0), 1e-12);
    EXPECT_NEAR(point.acceleration[0], 0.0, 1e-12);
  }
  for (int tick = 0; tick <= 1000; ++tick) {
    const auto point = curve->sample(duration * tick / 1000.0);
    EXPECT_GE(point.position[0], -1e-9);
    EXPECT_LE(point.position[0], 100.0 + 1e-9);
    EXPECT_GE(point.velocity[0], -1e-9);
    EXPECT_LE(point.velocity[0], 18.0 + 1e-9);
    EXPECT_LE(std::abs(point.acceleration[0]), 6.0 + 1e-9);
    EXPECT_LE(std::abs(point.jerk[0]), 6.0 + 1e-9);
  }
  const auto last = curve->sample(duration);
  EXPECT_EQ(last.position, end.position);
  EXPECT_EQ(last.velocity, end.velocity);
  EXPECT_EQ(last.acceleration, end.acceleration);
}

TEST(TrajectoryCurve, RestToRestStateIsContinuousAcrossPhaseBoundaries) {
  TrajectoryCurve::State start;
  TrajectoryCurve::State end;
  end.position[0] = 100.0;
  const auto curve = TrajectoryCurve::create(start, end, 1.0, {18.0, 2.5, 6.0, 6.0, 6.0, 6.0});
  ASSERT_TRUE(curve);
  constexpr double epsilon = 1e-7;
  const double cruise_end = 4.0 + 28.0 / 18.0;
  for (const double time :
       {0.0, 1.0, 3.0, 4.0, cruise_end, cruise_end + 1.0, cruise_end + 3.0, curve->durationSeconds()
       }) {
    const auto before = curve->sample(time - epsilon);
    const auto after = curve->sample(time + epsilon);
    EXPECT_NEAR(before.position[0], after.position[0], 36.0 * epsilon + 1e-10);
    EXPECT_NEAR(before.velocity[0], after.velocity[0], 12.0 * epsilon + 1e-10);
    EXPECT_NEAR(before.acceleration[0], after.acceleration[0], 12.0 * epsilon + 1e-10);
  }
}

TEST(TrajectoryCurve, ShortRestToRestLegsReducePeakSpeedWithoutOvershoot) {
  for (const double distance : {1e-6, 1.0, 10.0, 12.0, 40.0, 72.0}) {
    TrajectoryCurve::State start;
    TrajectoryCurve::State end;
    end.position[0] = distance;
    const auto curve = TrajectoryCurve::create(start, end, 0.05, {18.0, 2.5, 6.0, 6.0, 6.0, 6.0});
    ASSERT_TRUE(curve);
    EXPECT_TRUE(curve->withinLimits());
    const double peak_speed = curve->sample(curve->durationSeconds() / 2.0).velocity[0];
    if (distance < 72.0) {
      EXPECT_LT(peak_speed, 18.0);
    } else {
      EXPECT_NEAR(peak_speed, 18.0, 1e-9);
    }
    for (int tick = 0; tick <= 1000; ++tick) {
      const auto point = curve->sample(curve->durationSeconds() * tick / 1000.0);
      EXPECT_GE(point.position[0], -1e-9);
      EXPECT_LE(point.position[0], distance + 1e-9);
      EXPECT_GE(point.velocity[0], -1e-9);
      EXPECT_LE(point.velocity[0], 18.0 + 1e-9);
      EXPECT_LE(std::abs(point.acceleration[0]), 6.0 + 1e-9);
      EXPECT_LE(std::abs(point.jerk[0]), 6.0 + 1e-9);
    }
    const auto approaching_end = curve->sample(curve->durationSeconds() - 1e-8);
    EXPECT_NEAR(approaching_end.position[0], distance, 1e-8);
    EXPECT_NEAR(approaching_end.velocity[0], 0.0, 1e-8);
    EXPECT_NEAR(approaching_end.acceleration[0], 0.0, 1e-7);
  }
}

TEST(TrajectoryCurve, RestToRestRespectsHorizontalAndVerticalLimitsInAnyDirection) {
  const auto envelope = limits();
  for (const std::array<double, 3> displacement :
       {std::array<double, 3>{-100.0, 0.0, 0.0},
        {60.0, -80.0, 0.0},
        {0.0, 0.0, 30.0},
        {0.0, 0.0, -30.0},
        {60.0, -80.0, 30.0}}) {
    TrajectoryCurve::State start;
    start.position = {3.0, -2.0, 5.0};
    TrajectoryCurve::State end;
    for (std::size_t axis = 0; axis < 3U; ++axis) {
      end.position[axis] = start.position[axis] + displacement[axis];
    }
    const auto curve = TrajectoryCurve::create(start, end, 1.0, envelope);
    ASSERT_TRUE(curve);
    EXPECT_TRUE(curve->withinLimits());
    for (int tick = 0; tick <= 1000; ++tick) {
      const auto point = curve->sample(curve->durationSeconds() * tick / 1000.0);
      EXPECT_LE(std::hypot(point.velocity[0], point.velocity[1]), envelope.max_speed_xy_m_s + 1e-9);
      EXPECT_LE(std::abs(point.velocity[2]), envelope.max_speed_z_m_s + 1e-9);
      EXPECT_LE(
        std::hypot(point.acceleration[0], point.acceleration[1]),
        envelope.max_acceleration_xy_m_s2 + 1e-9
      );
      EXPECT_LE(std::abs(point.acceleration[2]), envelope.max_acceleration_z_m_s2 + 1e-9);
      EXPECT_LE(std::hypot(point.jerk[0], point.jerk[1]), envelope.max_jerk_xy_m_s3 + 1e-9);
      EXPECT_LE(std::abs(point.jerk[2]), envelope.max_jerk_z_m_s3 + 1e-9);
    }
    const auto approaching_end = curve->sample(curve->durationSeconds() - 1e-8);
    for (std::size_t axis = 0; axis < 3U; ++axis) {
      EXPECT_NEAR(approaching_end.position[axis], end.position[axis], 1e-8);
    }
  }
}

TEST(TrajectoryCurve, RestToRestPreservesMinimumDurationAndStationaryHold) {
  TrajectoryCurve::State start;
  TrajectoryCurve::State end;
  end.position[0] = 100.0;
  const auto curve = TrajectoryCurve::create(start, end, 30.0, limits());
  ASSERT_TRUE(curve);
  EXPECT_NEAR(curve->durationSeconds(), 30.0, 1e-12);
  EXPECT_TRUE(curve->withinLimits());
  EXPECT_LT(curve->sample(15.0).velocity[0], limits().max_speed_xy_m_s);
  EXPECT_NEAR(curve->sample(30.0 - 1e-8).position[0], 100.0, 1e-8);
  const auto hold = TrajectoryCurve::create(start, start, 2.0, limits());
  ASSERT_TRUE(hold);
  EXPECT_EQ(hold->sample(1.0).position, start.position);
  EXPECT_EQ(hold->sample(1.0).velocity, start.velocity);
  EXPECT_EQ(hold->sample(1.0).acceleration, start.acceleration);
}

}  // namespace
