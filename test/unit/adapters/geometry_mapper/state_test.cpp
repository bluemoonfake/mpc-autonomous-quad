#include <array>
#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "adapters/geometry_mapper.hpp"
#include "estimation/state_admission.hpp"

namespace {

using mpc_controller::frame::Px4AngularVelocitySample;
using mpc_controller::frame::Px4AttitudeSample;
using mpc_controller::frame::Px4LocalPositionSample;
using mpc_controller::frame::VehicleStateData;
namespace admission = mpc_controller::state_admission;

Px4LocalPositionSample validPosition() {
  Px4LocalPositionSample sample;
  sample.timestamp_sample = 1000000;
  sample.xy_valid = true;
  sample.z_valid = true;
  sample.v_xy_valid = true;
  sample.v_z_valid = true;
  sample.heading_good_for_control = true;
  sample.position_ned = {1.0, 2.0, -3.0};
  sample.velocity_ned = {4.0, 5.0, -6.0};
  sample.acceleration_ned = {7.0, 8.0, -9.0};
  return sample;
}

Px4AttitudeSample validAttitude() {
  Px4AttitudeSample sample;
  sample.timestamp_sample = 1000100;
  return sample;
}

Px4AngularVelocitySample validRate() {
  Px4AngularVelocitySample sample;
  sample.timestamp_sample = 1000200;
  sample.body_rate_frd = {0.1, -0.2, 0.3};
  return sample;
}

TEST(VehicleStateMapper, ConvertsNedVectorsToEnuAndPreservesUnits) {
  VehicleStateData output;
  ASSERT_TRUE(mpc_controller::frame::convert(validPosition(), validAttitude(), validRate(), output)
  );

  EXPECT_EQ(output.position_enu, (std::array<double, 3>{2.0, 1.0, 3.0}));
  EXPECT_EQ(output.velocity_enu, (std::array<double, 3>{5.0, 4.0, 6.0}));
  EXPECT_EQ(output.acceleration_enu, (std::array<double, 3>{8.0, 7.0, 9.0}));
  EXPECT_TRUE(output.position_valid);
  EXPECT_TRUE(output.velocity_valid);
  EXPECT_TRUE(output.acceleration_valid);
  EXPECT_TRUE(output.attitude_valid);
  EXPECT_TRUE(output.body_rate_valid);
  EXPECT_TRUE(output.heading_valid);
  EXPECT_TRUE(output.control_ready);
}

TEST(VehicleStateMapper, IdentityPx4AttitudeHasNinetyDegreeEnuHeading) {
  VehicleStateData output;
  ASSERT_TRUE(mpc_controller::frame::convert(validPosition(), validAttitude(), validRate(), output)
  );

  // PX4 FRD/NED identity points the vehicle toward NED north. In ENU that
  // heading is +Y, so the ENU yaw is +pi/2.
  EXPECT_NEAR(output.yaw_enu, 0.5 * M_PI, 1.0e-12);
  EXPECT_NEAR(output.body_flu_to_world_enu[0], std::sqrt(0.5), 1.0e-12);
  EXPECT_NEAR(output.body_flu_to_world_enu[3], std::sqrt(0.5), 1.0e-12);
}

TEST(VehicleStateMapper, RejectsInvalidFlagsNonFiniteValuesAndZeroQuaternion) {
  auto position = validPosition();
  position.xy_valid = false;
  VehicleStateData output;
  EXPECT_FALSE(mpc_controller::frame::convert(position, validAttitude(), validRate(), output));

  position = validPosition();
  position.acceleration_ned[1] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(mpc_controller::frame::convert(position, validAttitude(), validRate(), output));

  auto attitude = validAttitude();
  attitude.body_frd_to_world_ned = {0.0, 0.0, 0.0, 0.0};
  EXPECT_FALSE(mpc_controller::frame::convert(validPosition(), attitude, validRate(), output));
  EXPECT_FALSE(output.attitude_valid);
}

TEST(MeasuredStateAdmission, TracksTimestampDomainsIndependently) {
  admission::TimestampHistory history;
  EXPECT_TRUE(admission::acceptTimestamp(history, 100).accepted);
  EXPECT_FALSE(admission::acceptTimestamp(history, 99).accepted);
  EXPECT_TRUE(admission::acceptTimestamp(history, 100).accepted);

  const auto switched = admission::acceptTimestamp(history, 1000000000000ULL);
  EXPECT_TRUE(switched.accepted);
  EXPECT_TRUE(switched.domain_switched);
  const auto switchedBack = admission::acceptTimestamp(history, 999999999999ULL);
  EXPECT_TRUE(switchedBack.accepted);
  EXPECT_TRUE(switchedBack.domain_switched);
  EXPECT_TRUE(admission::acceptTimestamp(history, 1000000000100ULL).accepted);
  EXPECT_FALSE(admission::acceptTimestamp(history, 0).accepted);
}

TEST(MeasuredStateAdmission, RejectsInvalidOrExcessiveVerticalAcceleration) {
  admission::AccelerationGate gate;
  gate.max_abs_z_m_s2 = 5.0;
  EXPECT_TRUE(gate.valid());
  EXPECT_TRUE(gate.accept({1.0, -2.0, 5.0}));
  EXPECT_FALSE(gate.accept({1.0, -2.0, 5.01}));
  EXPECT_FALSE(gate.accept({1.0, -2.0, std::numeric_limits<double>::quiet_NaN()}));

  gate.max_abs_z_m_s2 = 0.0;
  EXPECT_FALSE(gate.valid());
  EXPECT_FALSE(gate.accept({0.0, 0.0, 0.0}));
}

admission::Timing timing(std::uint64_t timestamp, double age) {
  admission::Timing result;
  result.sample_time = timestamp;
  result.age = age;
  result.received = true;
  return result;
}

TEST(MeasuredStateAdmission, AcceptsFreshSynchronizedStreamsWithinSkew) {
  const auto decision = admission::evaluate(
    timing(1000000, 0.05), timing(1000500, 0.10), timing(1000800, 0.0), 0.25, 0.001
  );
  EXPECT_TRUE(decision.valid);
  EXPECT_EQ(decision.reason, admission::Reject::none);
  EXPECT_NEAR(decision.skew, 0.0008, 1.0e-15);
}

TEST(MeasuredStateAdmission, ReportsEachRejectionReason) {
  const auto base_position = timing(1000000, 0.05);
  const auto base_attitude = timing(1000100, 0.05);
  const auto base_rate = timing(1000200, 0.05);

  auto decision = admission::evaluate(timing(1000000, 0.26), base_attitude, base_rate, 0.25, 0.01);
  EXPECT_EQ(decision.reason, admission::Reject::position_stale);

  decision = admission::evaluate(base_position, timing(1000100, 0.26), base_rate, 0.25, 0.01);
  EXPECT_EQ(decision.reason, admission::Reject::attitude_stale);

  decision = admission::evaluate(base_position, base_attitude, timing(1000200, 0.26), 0.25, 0.01);
  EXPECT_EQ(decision.reason, admission::Reject::rate_stale);

  decision = admission::evaluate(timing(0, 0.05), base_attitude, base_rate, 0.25, 0.01);
  EXPECT_EQ(decision.reason, admission::Reject::timestamp);

  decision = admission::evaluate(base_position, base_attitude, timing(1020000, 0.05), 0.25, 0.01);
  EXPECT_EQ(decision.reason, admission::Reject::sample_skew);

  decision = admission::evaluate(
    base_position, base_attitude, base_rate, std::numeric_limits<double>::quiet_NaN(), 0.01
  );
  EXPECT_EQ(decision.reason, admission::Reject::invalid_configuration);
  EXPECT_STREQ(admission::reasonName(decision.reason), "INVALID_CONFIGURATION");
}

}  // namespace
