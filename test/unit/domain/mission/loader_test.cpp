#include <array>
#include <string>

#include <gtest/gtest.h>

#include "trajectory/mission_loader.hpp"
#include "trajectory/trajectory_generator.hpp"

namespace {

std::string fixturePath(const std::string &file_name) {
  return std::string(MPC_TEST_FIXTURE_DIR) + "/missions/" + file_name;
}

mpc_controller::mission::MissionTrajectory makeGenerator() {
  mpc_controller::mission::MissionTrajectory::Config config;
  config.reference.hold_position = {0.0, 0.0, 1.0};
  config.reference.hold_yaw_rad = 0.0;
  return mpc_controller::mission::MissionTrajectory(config);
}

void setVehicleState(
  mpc_controller::mission::MissionTrajectory &generator, std::array<double, 3> position, double yaw
) {
  mpc_controller::mission::MissionTrajectory::VehicleState state;
  state.position = position;
  state.yaw = yaw;
  state.valid = true;
  generator.updateVehicleState(state);
}

TEST(RuntimeMissionLoader, ValidPathReplacesAndStartsMission) {
  auto generator = makeGenerator();
  setVehicleState(generator, {2.0, -1.0, 1.5}, 0.25);
  mpc_controller::mission::RuntimeMissionLoader loader(generator);

  const auto result = loader.loadAndStart(fixturePath("minimal_mission.json"), 10.0);

  EXPECT_TRUE(result.success) << result.message;
  EXPECT_TRUE(generator.active());
  EXPECT_FALSE(generator.waypoints().empty());
}

TEST(RuntimeMissionLoader, StartsRtlAtMeasuredStartAndMissionAltitude) {
  auto generator = makeGenerator();
  setVehicleState(generator, {2.0, -1.0, 2.0}, 0.25);
  mpc_controller::mission::RuntimeMissionLoader loader(generator);

  const auto result = loader.loadAndStart(fixturePath("rtl_mission.json"), 10.0);

  ASSERT_TRUE(result.success) << result.message;
  ASSERT_EQ(generator.waypoints().size(), 3U);
  EXPECT_EQ(generator.waypoints().back().id, "return_home");
  EXPECT_EQ(generator.waypoints().back().position, (std::array<double, 3>{2.0, -1.0, 5.0}));
}

TEST(RuntimeMissionLoader, FailedReplacementClearsOldMissionAndHoldsCurrentPose) {
  auto generator = makeGenerator();
  setVehicleState(generator, {2.0, -1.0, 1.5}, 0.25);
  mpc_controller::mission::RuntimeMissionLoader loader(generator);
  ASSERT_TRUE(loader.loadAndStart(fixturePath("minimal_mission.json"), 10.0).success);
  ASSERT_TRUE(generator.active());

  setVehicleState(generator, {7.0, 3.0, 4.0}, -0.5);
  const auto result = loader.loadAndStart(fixturePath("malformed_mission.json"), 11.0);

  EXPECT_FALSE(result.success);
  EXPECT_FALSE(generator.active());
  EXPECT_TRUE(generator.waypoints().empty());
  EXPECT_FALSE(generator.start(12.0));
  const auto hold = generator.update(12.0);
  ASSERT_FALSE(hold.samples.empty());
  EXPECT_EQ(hold.samples.front().position, (std::array<double, 3>{7.0, 3.0, 4.0}));
  EXPECT_DOUBLE_EQ(hold.samples.front().yaw, -0.5);
}

TEST(RuntimeMissionLoader, EmptyPathFailsWithNoExecutableMission) {
  auto generator = makeGenerator();
  setVehicleState(generator, {1.0, 2.0, 3.0}, 0.0);
  mpc_controller::mission::RuntimeMissionLoader loader(generator);

  const auto result = loader.loadAndStart("", 10.0);

  EXPECT_FALSE(result.success);
  EXPECT_TRUE(generator.waypoints().empty());
  EXPECT_FALSE(generator.active());
}

TEST(RuntimeMissionLoader, MissingPathAbortsOldMissionAndHoldsCurrentPose) {
  auto generator = makeGenerator();
  setVehicleState(generator, {2.0, -1.0, 1.5}, 0.25);
  mpc_controller::mission::RuntimeMissionLoader loader(generator);
  ASSERT_TRUE(loader.loadAndStart(fixturePath("minimal_mission.json"), 10.0).success);

  setVehicleState(generator, {-4.0, 5.0, 2.5}, 1.0);
  const auto result = loader.loadAndStart(fixturePath("does_not_exist.json"), 11.0);

  EXPECT_FALSE(result.success);
  EXPECT_FALSE(generator.active());
  EXPECT_TRUE(generator.waypoints().empty());
  const auto hold = generator.update(12.0);
  ASSERT_FALSE(hold.samples.empty());
  EXPECT_EQ(hold.samples.front().position, (std::array<double, 3>{-4.0, 5.0, 2.5}));
  EXPECT_DOUBLE_EQ(hold.samples.front().yaw, 1.0);
}

TEST(RuntimeMissionLoader, InvalidLimitsFailSynchronouslyAndClearOldMission) {
  auto generator = makeGenerator();
  setVehicleState(generator, {2.0, -1.0, 1.5}, 0.25);
  mpc_controller::mission::RuntimeMissionLoader loader(generator);
  ASSERT_TRUE(loader.loadAndStart(fixturePath("minimal_mission.json"), 10.0).success);
  setVehicleState(generator, {7.0, 3.0, 4.0}, -0.5);

  const auto result = loader.loadAndStart(fixturePath("invalid_heading_rate.json"), 11.0);

  EXPECT_FALSE(result.success);
  EXPECT_FALSE(generator.active());
  EXPECT_TRUE(generator.waypoints().empty());
  const auto hold = generator.update(12.0);
  ASSERT_FALSE(hold.samples.empty());
  EXPECT_EQ(hold.samples.front().position, (std::array<double, 3>{7.0, 3.0, 4.0}));
}

TEST(RuntimeMissionLoader, ExplicitAbortClearsOldMissionAndHoldsCurrentPose) {
  auto generator = makeGenerator();
  setVehicleState(generator, {2.0, -1.0, 1.5}, 0.25);
  mpc_controller::mission::RuntimeMissionLoader loader(generator);
  ASSERT_TRUE(loader.loadAndStart(fixturePath("minimal_mission.json"), 10.0).success);

  setVehicleState(generator, {9.0, 8.0, 7.0}, -0.75);
  loader.abortToHold();

  EXPECT_FALSE(generator.active());
  EXPECT_TRUE(generator.waypoints().empty());
  EXPECT_FALSE(generator.start(12.0));
  const auto hold = generator.update(12.0);
  ASSERT_FALSE(hold.samples.empty());
  EXPECT_EQ(hold.samples.front().position, (std::array<double, 3>{9.0, 8.0, 7.0}));
  EXPECT_DOUBLE_EQ(hold.samples.front().yaw, -0.75);
}

}  // namespace
