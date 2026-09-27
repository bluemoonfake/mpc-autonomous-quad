#include <cmath>

#include <gtest/gtest.h>

#include "reference/reference_provider.hpp"

namespace {

using mpc_controller::reference::Horizon;
using mpc_controller::reference::Point;
using mpc_controller::reference::Trajectory;
using mpc_controller::reference::TrajectoryResampler;
using mpc_controller::reference::ValidatedTrajectory;

Trajectory makeTrajectory() {
  Trajectory trajectory;
  trajectory.header_time_seconds = 10.0;
  trajectory.limits.max_speed_xy = 4.0;
  trajectory.limits.max_speed_z = 1.5;
  trajectory.limits.max_acceleration_xy = 2.0;
  trajectory.limits.max_acceleration_z = 1.0;
  trajectory.limits.max_control_rate_xy = 3.0;
  trajectory.limits.max_control_rate_z = 2.0;
  trajectory.points = {
    Point{0.0, {0.0, 0.0, 1.0}, {1.0, 2.0, 3.0}, {4.0, 5.0, 6.0}, 0.0, 0.1},
    Point{2.0, {4.0, 8.0, 5.0}, {5.0, 6.0, 7.0}, {8.0, 9.0, 10.0}, 1.0, 0.3},
  };
  return trajectory;
}

TEST(TrajectoryResampler, InterpolatesPositionVelocityAccelerationAndYaw) {
  const auto trajectory = makeTrajectory();
  Point sample;

  ASSERT_TRUE(TrajectoryResampler::sampleAt(trajectory, 1.0, sample));
  EXPECT_DOUBLE_EQ(sample.time_from_start, 1.0);
  EXPECT_EQ(sample.position, (std::array<double, 3>{2.0, 4.0, 3.0}));
  EXPECT_EQ(sample.velocity, (std::array<double, 3>{3.0, 4.0, 5.0}));
  EXPECT_EQ(sample.acceleration, (std::array<double, 3>{6.0, 7.0, 8.0}));
  EXPECT_DOUBLE_EQ(sample.yaw, 0.5);
  EXPECT_DOUBLE_EQ(sample.yaw_rate, 0.2);
}

TEST(TrajectoryResampler, InterpolatesYawAcrossTheShortestWrap) {
  auto trajectory = makeTrajectory();
  trajectory.points[0].yaw = 179.0 * M_PI / 180.0;
  trajectory.points[1].yaw = -179.0 * M_PI / 180.0;
  Point sample;

  ASSERT_TRUE(TrajectoryResampler::sampleAt(trajectory, 1.0, sample));
  EXPECT_NEAR(sample.yaw, M_PI, 1.0e-12);
}

TEST(TrajectoryResampler, AppliesBoundaryAndHoldAfterEndPolicies) {
  auto trajectory = makeTrajectory();
  trajectory.hold_after_end = true;
  Point sample;

  ASSERT_TRUE(TrajectoryResampler::sampleAt(trajectory, -1.0, sample));
  EXPECT_DOUBLE_EQ(sample.time_from_start, 0.0);
  ASSERT_TRUE(TrajectoryResampler::sampleAt(trajectory, 3.0, sample));
  EXPECT_EQ(sample.position, trajectory.points.back().position);
  EXPECT_EQ(sample.velocity, (std::array<double, 3>{0.0, 0.0, 0.0}));
  EXPECT_EQ(sample.acceleration, (std::array<double, 3>{0.0, 0.0, 0.0}));
  EXPECT_DOUBLE_EQ(sample.yaw_rate, 0.0);
}

TEST(TrajectoryResampler, RejectsMalformedTrajectoryAtValidationBoundary) {
  auto trajectory = makeTrajectory();
  trajectory.points[1].time_from_start = trajectory.points[0].time_from_start;
  EXPECT_FALSE(TrajectoryResampler::validTrajectory(trajectory));

  ValidatedTrajectory validated;
  EXPECT_FALSE(validated.assign(std::move(trajectory)));
  EXPECT_FALSE(validated.valid());

  trajectory = makeTrajectory();
  trajectory.points[0].position[1] = NAN;
  EXPECT_FALSE(validated.assign(std::move(trajectory)));
  EXPECT_FALSE(validated.valid());
}

TEST(TrajectoryResampler, ValidatedSnapshotSupportsHorizonSampling) {
  ValidatedTrajectory validated;
  ASSERT_TRUE(validated.assign(makeTrajectory()));

  Horizon horizon;
  ASSERT_TRUE(TrajectoryResampler::buildHorizon(validated, 0.0, 0.1, 0.5, horizon));
  EXPECT_DOUBLE_EQ(horizon.limits.max_speed_xy, 4.0);
  EXPECT_DOUBLE_EQ(horizon.limits.max_control_rate_z, 2.0);
  EXPECT_DOUBLE_EQ(horizon.points[0].time_from_start, 0.1);
  EXPECT_DOUBLE_EQ(horizon.points[1].time_from_start, 0.6);
  EXPECT_TRUE(TrajectoryResampler::sampleAt(validated, 1.0, horizon.points[0]));
  EXPECT_DOUBLE_EQ(horizon.points[0].position[0], 2.0);
}

TEST(TrajectoryResampler, RejectsNonFiniteQueryTimes) {
  const auto trajectory = makeTrajectory();
  Point sample;
  Horizon horizon;

  EXPECT_FALSE(TrajectoryResampler::sampleAt(trajectory, NAN, sample));
  EXPECT_FALSE(TrajectoryResampler::sampleHorizon(trajectory, NAN, 0.1, 0.5, horizon));
  EXPECT_FALSE(TrajectoryResampler::sampleHorizon(trajectory, 0.0, NAN, 0.5, horizon));
  EXPECT_FALSE(TrajectoryResampler::sampleHorizon(trajectory, 0.0, 0.1, INFINITY, horizon));
}

TEST(TrajectoryResampler, RejectsInvalidTrackingLimits) {
  auto trajectory = makeTrajectory();
  trajectory.limits.max_speed_z = -0.1;
  EXPECT_FALSE(TrajectoryResampler::validTrajectory(trajectory));

  trajectory = makeTrajectory();
  trajectory.limits.max_control_rate_xy = INFINITY;
  ValidatedTrajectory validated;
  EXPECT_FALSE(validated.assign(std::move(trajectory)));
}

}  // namespace
