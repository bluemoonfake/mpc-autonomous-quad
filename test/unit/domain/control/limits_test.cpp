#include "mpc/limits.hpp"

#include <limits>

#include <gtest/gtest.h>

namespace {

using mpc_controller::reference::TrackingLimits;
using mpc_controller::translational::SolveLimits;

SolveLimits configured() {
  return {18.0, 3.0, 6.0, 5.0, 8.0, 4.0};
}

TEST(TrackingLimits, ZeroRequestsUseConfiguredEnvelope) {
  const TrackingLimits requested{};
  SolveLimits effective;
  ASSERT_TRUE(
    mpc_controller::translational::convertTrackingLimits(requested, configured(), effective)
  );
  EXPECT_DOUBLE_EQ(effective.max_speed_xy, 18.0);
  EXPECT_DOUBLE_EQ(effective.max_speed_z, 3.0);
  EXPECT_DOUBLE_EQ(effective.max_acceleration_xy, 6.0);
  EXPECT_DOUBLE_EQ(effective.max_acceleration_z, 5.0);
  EXPECT_DOUBLE_EQ(effective.max_control_rate_xy, 8.0);
  EXPECT_DOUBLE_EQ(effective.max_control_rate_z, 4.0);
}

TEST(TrackingLimits, PositiveRequestsTightenButNeverRelax) {
  const TrackingLimits requested{12.0, 6.0, 2.0, 9.0, 3.0, 9.0};
  SolveLimits effective;
  ASSERT_TRUE(
    mpc_controller::translational::convertTrackingLimits(requested, configured(), effective)
  );
  EXPECT_DOUBLE_EQ(effective.max_speed_xy, 12.0);
  EXPECT_DOUBLE_EQ(effective.max_speed_z, 3.0);
  EXPECT_DOUBLE_EQ(effective.max_acceleration_xy, 2.0);
  EXPECT_DOUBLE_EQ(effective.max_acceleration_z, 5.0);
  EXPECT_DOUBLE_EQ(effective.max_control_rate_xy, 3.0);
  EXPECT_DOUBLE_EQ(effective.max_control_rate_z, 4.0);
}

TEST(TrackingLimits, NegativeOrNonFiniteRequestsAreRejected) {
  TrackingLimits requested{};
  SolveLimits effective;
  requested.max_speed_xy = -1.0;
  EXPECT_FALSE(
    mpc_controller::translational::convertTrackingLimits(requested, configured(), effective)
  );

  requested = {};
  requested.max_control_rate_z = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(
    mpc_controller::translational::convertTrackingLimits(requested, configured(), effective)
  );
}

TEST(TrackingLimits, InvalidConfiguredEnvelopeIsRejected) {
  const TrackingLimits requested{};
  auto invalid = configured();
  invalid.max_acceleration_xy = 0.0;
  SolveLimits effective;
  EXPECT_FALSE(mpc_controller::translational::convertTrackingLimits(requested, invalid, effective));
}

}  // namespace
