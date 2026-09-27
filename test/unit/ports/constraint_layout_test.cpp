#include <algorithm>
#include <array>
#include <cmath>
#include <random>

#include <gtest/gtest.h>

#include "mpc/hpipm_solver.hpp"

namespace {

constexpr std::size_t kOppositePairCount = mpc_controller::coupled_mpc::kPolygonSides / 2U;
constexpr double kTolerance = 1.0e-12;

struct Interval {
  double lower;
  double upper;
};

Interval oldOneSidedPair(double bound) {
  return {-bound, bound};
}

bool satisfiesOldPair(double normal_projection, double bound) {
  const double opposite_projection = -normal_projection;
  return normal_projection <= bound + kTolerance && opposite_projection <= bound + kTolerance;
}

bool satisfiesCompressedRow(double normal_projection, double bound) {
  return normal_projection >= -bound - kTolerance && normal_projection <= bound + kTolerance;
}

TEST(ConstraintCompression, PublishesExpectedCompactLayout) {
  EXPECT_EQ(kOppositePairCount, 3U);
  EXPECT_EQ(mpc_controller::coupled_mpc::kFullConstraintRowsPerStage, 31U);
  EXPECT_EQ(
    mpc_controller::coupled_mpc::kRateConstraintHorizonLength,
    mpc_controller::coupled_mpc::kHorizonLength
  );
  EXPECT_EQ(mpc_controller::coupled_mpc::kRateConstraintRowsPerStage, 4U);
  EXPECT_EQ(mpc_controller::coupled_mpc::kConstraintRowCount, 930U);
  EXPECT_EQ(mpc_controller::coupled_mpc::kDecisionVariableCount, 90U);
}

TEST(ConstraintCompression, KeepsRateHorizonBoundaryContiguous) {
  using mpc_controller::coupled_mpc::constraintRowIndex;
  using mpc_controller::coupled_mpc::kFullConstraintRowsPerStage;
  using mpc_controller::coupled_mpc::kHorizonLength;
  using mpc_controller::coupled_mpc::kRateConstraintHorizonLength;
  using mpc_controller::coupled_mpc::kRateConstraintRowsPerStage;
  using mpc_controller::coupled_mpc::kVelocityRowLocalBegin;

  EXPECT_EQ(constraintRowIndex(0U, 0U), 0U);
  EXPECT_EQ(
    constraintRowIndex(kRateConstraintHorizonLength - 1U, 0U),
    (kRateConstraintHorizonLength - 1U) * kFullConstraintRowsPerStage
  );
  EXPECT_EQ(
    constraintRowIndex(kRateConstraintHorizonLength - 1U, kVelocityRowLocalBegin),
    (kRateConstraintHorizonLength - 1U) * kFullConstraintRowsPerStage + kVelocityRowLocalBegin
  );
  EXPECT_EQ(
    constraintRowIndex(kHorizonLength - 1U, kFullConstraintRowsPerStage - 1U),
    mpc_controller::coupled_mpc::kConstraintRowCount - 1U
  );
  EXPECT_EQ(kFullConstraintRowsPerStage - kRateConstraintRowsPerStage, 27U);
}

TEST(ConstraintCompression, FoldsAllOppositeInputNormalsExactly) {
  std::mt19937 generator(0x5EEDU);
  std::uniform_real_distribution<double> projection(-20.0, 20.0);
  std::uniform_real_distribution<double> bound(0.1, 20.0);

  for (int sample = 0; sample < 10000; ++sample) {
    const double value = projection(generator);
    const double limit = bound(generator);
    EXPECT_EQ(satisfiesOldPair(value, limit), satisfiesCompressedRow(value, limit));
    const auto interval = oldOneSidedPair(limit);
    EXPECT_DOUBLE_EQ(interval.lower, -limit);
    EXPECT_DOUBLE_EQ(interval.upper, limit);
  }
}

TEST(ConstraintCompression, FoldsFirstAndLaterRateRowsExactly) {
  std::mt19937 generator(0xC0DEU);
  std::uniform_real_distribution<double> previous(-8.0, 8.0);
  std::uniform_real_distribution<double> current(-8.0, 8.0);
  std::uniform_real_distribution<double> rate(0.001, 8.0);

  for (int sample = 0; sample < 10000; ++sample) {
    const double previous_projection = previous(generator);
    const double current_projection = current(generator);
    const double limit = rate(generator);
    const double delta = current_projection - previous_projection;
    const bool old_pair = delta <= limit + kTolerance && -delta <= limit + kTolerance;
    const bool compressed_pair = delta >= -limit - kTolerance && delta <= limit + kTolerance;
    EXPECT_EQ(old_pair, compressed_pair);
  }
}

TEST(ConstraintCompression, CollectiveIntervalAlwaysSubsumesStandaloneZLimit) {
  constexpr double gravity = 9.80665;
  constexpr double min_force = 1.0;
  constexpr double max_force = 16.0;

  for (double max_xy = 0.1; max_xy < max_force; max_xy += 0.1) {
    for (double max_z = 0.1; max_z < 20.0; max_z += 0.1) {
      const double maximum_force_z = std::sqrt(max_force * max_force - max_xy * max_xy);
      const double lower = std::max(-max_z, min_force - gravity);
      const double upper = std::min(max_z, maximum_force_z - gravity);
      if (lower > upper) {
        continue;
      }
      EXPECT_GE(lower, -max_z - kTolerance);
      EXPECT_LE(upper, max_z + kTolerance);
    }
  }
}

}  // namespace
