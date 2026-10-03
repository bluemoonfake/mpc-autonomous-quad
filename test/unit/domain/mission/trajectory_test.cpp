#include <cmath>

#include <gtest/gtest.h>

#include "trajectory/trajectory_generator.hpp"

namespace {

mpc_controller::mission::Mission makeMission() {
  mpc_controller::mission::Mission mission;
  mission.valid = true;
  mission.defaults.horizontal_velocity_m_s = 2.0;
  mission.defaults.vertical_velocity_m_s = 1.0;

  mpc_controller::mission::MissionItem takeoff;
  takeoff.type = mpc_controller::mission::ItemType::Takeoff;
  takeoff.id = "takeoff";
  takeoff.waypoint.position_enu[2] = 5.0;
  mission.items.push_back(takeoff);

  mpc_controller::mission::MissionItem waypoint;
  waypoint.type = mpc_controller::mission::ItemType::Waypoint;
  waypoint.id = "wp1";
  waypoint.waypoint.position_enu = {4.0, 0.0, 5.0};
  mission.items.push_back(waypoint);
  return mission;
}

mpc_controller::mission::Mission makeTwoWaypointMission() {
  auto mission = makeMission();
  mpc_controller::mission::MissionItem waypoint;
  waypoint.type = mpc_controller::mission::ItemType::Waypoint;
  waypoint.id = "wp2";
  // The successor intentionally reverses lateral direction.  A horizon that
  // crosses the unaccepted wp1 would otherwise command this negative Y leg.
  waypoint.waypoint.position_enu = {8.0, -6.0, 5.0};
  mission.items.push_back(waypoint);
  return mission;
}

mpc_controller::mission::Mission makeReturnMission() {
  auto mission = makeMission();
  mpc_controller::mission::MissionItem rtl;
  rtl.type = mpc_controller::mission::ItemType::Rtl;
  rtl.id = "return_home";
  mission.items.push_back(rtl);
  return mission;
}

mpc_controller::mission::Mission makeSingleWaypointMission(
  double x,
  double z,
  double hold_duration_s = 0.0,
  mpc_controller::mission::ItemType type = mpc_controller::mission::ItemType::Waypoint
) {
  mpc_controller::mission::Mission mission;
  mission.valid = true;
  mission.defaults.horizontal_velocity_m_s = 2.0;
  mission.defaults.vertical_velocity_m_s = 1.0;

  mpc_controller::mission::MissionItem waypoint;
  waypoint.type = type;
  waypoint.id = type == mpc_controller::mission::ItemType::Land ? "landing" : "waypoint";
  waypoint.waypoint.position_enu = {x, 0.0, z};
  mission.items.push_back(waypoint);

  if (hold_duration_s > 0.0) {
    mpc_controller::mission::MissionItem hold;
    hold.type = mpc_controller::mission::ItemType::Hold;
    hold.hold.duration_seconds = hold_duration_s;
    mission.items.push_back(hold);
  }
  return mission;
}

mpc_controller::mission::Mission makeFlyThroughMission() {
  mpc_controller::mission::Mission mission;
  mission.valid = true;
  mission.defaults.horizontal_velocity_m_s = 4.0;
  mission.defaults.vertical_velocity_m_s = 1.0;
  for (const auto &[id, position] :
       {std::pair<const char *, std::array<double, 3>>{"wp1", {4.0, 0.0, 1.0}},
        std::pair<const char *, std::array<double, 3>>{"wp2", {8.0, 4.0, 1.0}},
        std::pair<const char *, std::array<double, 3>>{"wp3", {12.0, 4.0, 1.0}}}) {
    mpc_controller::mission::MissionItem waypoint;
    waypoint.type = mpc_controller::mission::ItemType::Waypoint;
    waypoint.id = id;
    waypoint.waypoint.position_enu = position;
    mission.items.push_back(waypoint);
  }
  return mission;
}

TEST(MissionTrajectory, ProducesDeterministicRollingHorizonWithoutRos) {
  mpc_controller::mission::MissionTrajectory::Config config;
  config.reference.hold_position = {0.0, 0.0, 1.0};
  config.horizon_seconds = 3.0;
  config.sample_period_seconds = 0.1;
  mpc_controller::mission::MissionTrajectory generator(config);

  std::string error;
  ASSERT_TRUE(generator.setMission(makeMission(), error)) << error;
  mpc_controller::mission::MissionTrajectory::VehicleState state;
  state.position = {0.0, 0.0, 1.0};
  state.valid = true;
  generator.updateVehicleState(state);
  ASSERT_TRUE(generator.start(10.0));

  const auto first = generator.update(12.0);
  const auto repeated = generator.update(12.0);
  ASSERT_EQ(first.samples.size(), 31U);
  ASSERT_EQ(first.samples.size(), repeated.samples.size());
  EXPECT_DOUBLE_EQ(first.samples.front().position[2], repeated.samples.front().position[2]);
  EXPECT_GT(first.samples.front().position[2], 1.0);
  EXPECT_LT(first.samples.front().position[2], 5.0);
  EXPECT_GT(first.samples.front().velocity[2], 0.0);
}

TEST(MissionTrajectory, StopToStopSprintCruisesAt18WithMissionAccelerationAndPlannerJerk) {
  auto mission = makeSingleWaypointMission(100.0, 1.0);
  mission.defaults.horizontal_velocity_m_s = 18.0;
  mission.defaults.maximum_acceleration_m_s2 = 6.0;
  mission.defaults.maximum_jerk_m_s3 = 8.0;
  mpc_controller::mission::MissionTrajectory::Config config;
  config.planner_max_speed_xy_m_s = 18.0;
  config.planner_max_acceleration_xy_m_s2 = 8.0;
  config.planner_max_jerk_xy_m_s3 = 6.0;
  config.horizon_seconds = 12.0;
  config.sample_period_seconds = 0.01;
  mpc_controller::mission::MissionTrajectory generator(config);
  std::string error;
  ASSERT_TRUE(generator.setMission(mission, error)) << error;
  ASSERT_TRUE(generator.start(0.0));
  const auto update = generator.update(0.0);
  ASSERT_EQ(update.samples.size(), 1201U);
  double peak_speed = 0.0;
  int cruise_samples = 0;
  for (std::size_t index = 0; index < update.samples.size(); ++index) {
    const auto &point = update.samples[index];
    const double speed = std::hypot(point.velocity[0], point.velocity[1]);
    peak_speed = std::max(peak_speed, speed);
    EXPECT_LE(speed, 18.0 + 1e-9);
    EXPECT_LE(std::hypot(point.acceleration[0], point.acceleration[1]), 6.0 + 1e-9);
    if (std::abs(speed - 18.0) < 1e-9) {
      ++cruise_samples;
      EXPECT_NEAR(point.acceleration[0], 0.0, 1e-9);
    }
    if (index > 0U) {
      EXPECT_LE(
        std::abs(point.acceleration[0] - update.samples[index - 1].acceleration[0]) /
          config.sample_period_seconds,
        6.0 + 1e-9
      );
    }
  }
  EXPECT_NEAR(peak_speed, 18.0, 1e-9);
  EXPECT_GE(cruise_samples, 150);
  EXPECT_EQ(update.samples.back().position, (std::array<double, 3>{100.0, 0.0, 1.0}));
  EXPECT_EQ(update.samples.back().velocity, (std::array<double, 3>{}));
  EXPECT_EQ(update.samples.back().acceleration, (std::array<double, 3>{}));
}

TEST(MissionTrajectory, AdvancesUsingMeasuredVehicleState) {
  mpc_controller::mission::MissionTrajectory generator({});
  std::string error;
  ASSERT_TRUE(generator.setMission(makeMission(), error)) << error;

  mpc_controller::mission::MissionTrajectory::VehicleState state;
  state.position = {0.0, 0.0, 1.0};
  state.valid = true;
  generator.updateVehicleState(state);
  ASSERT_TRUE(generator.start(0.0));

  state.position = {0.0, 0.0, 5.0};
  generator.updateVehicleState(state);
  const auto update = generator.update(4.0);
  EXPECT_TRUE(update.waypoint_reached);
  EXPECT_FALSE(update.mission_completed);
  EXPECT_EQ(update.reached_waypoint_index, 0U);
  EXPECT_EQ(generator.currentWaypointIndex(), 0U);
  generator.update(100.0);
  EXPECT_EQ(generator.currentWaypointIndex(), 1U);
}

TEST(MissionTrajectory, BindsLocalMissionToMeasuredStartOrigin) {
  auto mission = makeMission();
  mpc_controller::mission::MissionTrajectory generator({});
  std::string error;
  ASSERT_TRUE(generator.setMission(mission, error)) << error;

  mpc_controller::mission::MissionTrajectory::VehicleState state;
  state.position = {7.0, -4.0, 1.0};
  state.valid = true;
  generator.updateVehicleState(state);
  ASSERT_TRUE(generator.start(0.0));

  ASSERT_EQ(generator.waypoints().size(), 2U);
  EXPECT_EQ(generator.waypoints()[0].position, (std::array<double, 3>{7.0, -4.0, 5.0}));
  EXPECT_EQ(generator.waypoints()[1].position, (std::array<double, 3>{11.0, -4.0, 5.0}));

  const auto initial_reference = generator.update(0.0);
  ASSERT_FALSE(initial_reference.samples.empty());
  EXPECT_NEAR(initial_reference.samples.front().position[0], 7.0, 1.0e-9);
  EXPECT_NEAR(initial_reference.samples.front().position[1], -4.0, 1.0e-9);

  // A restarted mission must rebind from the saved local coordinates rather
  // than applying the previous origin offset a second time.
  state.position = {-2.0, 9.0, 5.0};
  generator.updateVehicleState(state);
  ASSERT_TRUE(generator.start(1.0));
  EXPECT_EQ(generator.waypoints()[0].position, (std::array<double, 3>{-2.0, 9.0, 5.0}));
  EXPECT_EQ(generator.waypoints()[1].position, (std::array<double, 3>{2.0, 9.0, 5.0}));
}

TEST(MissionTrajectory, BindsLocalMissionToMeasuredStartYaw) {
  auto mission = makeMission();
  mission.items[1].waypoint.heading_rad = 0.25;
  mpc_controller::mission::MissionTrajectory generator({});
  std::string error;
  ASSERT_TRUE(generator.setMission(mission, error)) << error;

  mpc_controller::mission::MissionTrajectory::VehicleState state;
  state.position = {7.0, -4.0, 1.0};
  state.yaw = M_PI_2;
  state.valid = true;
  generator.updateVehicleState(state);
  ASSERT_TRUE(generator.start(0.0));

  ASSERT_EQ(generator.waypoints().size(), 2U);
  // The local +X leg becomes world +Y at a 90-degree mission-start yaw.
  EXPECT_EQ(generator.waypoints()[1].position, (std::array<double, 3>{7.0, 0.0, 5.0}));
  EXPECT_NEAR(generator.waypoints()[1].heading_rad, 0.25 + M_PI_2, 1.0e-12);

  const auto initial_reference = generator.update(0.0);
  ASSERT_FALSE(initial_reference.samples.empty());
  EXPECT_NEAR(initial_reference.samples.front().yaw, M_PI_2, 1.0e-12);
}

TEST(MissionTrajectory, FollowsCourseSmoothlyAcrossWaypointsAndRetainsFinalYaw) {
  auto mission = makeFlyThroughMission();
  // Explicit mission headings must not override course-following yaw.
  for (auto &item : mission.items) {
    item.waypoint.heading_rad = -1.2;
  }
  mpc_controller::mission::MissionTrajectory::Config config;
  config.horizon_seconds = 5.0;
  mpc_controller::mission::MissionTrajectory generator(config);
  std::string error;
  ASSERT_TRUE(generator.setMission(mission, error)) << error;
  mpc_controller::mission::MissionTrajectory::VehicleState state;
  state.position = {0.0, 0.0, 1.0};
  state.yaw = 0.7;
  state.valid = true;
  generator.updateVehicleState(state);
  ASSERT_TRUE(generator.start(0.0));
  auto previous = generator.update(0.0).samples.front();
  EXPECT_DOUBLE_EQ(previous.yaw, state.yaw);
  EXPECT_DOUBLE_EQ(previous.yaw_rate, 0.0);
  double largest_turn = 0.0;
  bool completed = false;
  constexpr double dt = 0.01;
  for (int tick = 1; tick <= 4000; ++tick) {
    state.position = previous.position;
    state.velocity = previous.velocity;
    state.yaw = previous.yaw;
    generator.updateVehicleState(state);
    const auto update = generator.update(tick * dt);
    const auto &point = update.samples.front();
    const double delta =
      std::atan2(std::sin(point.yaw - previous.yaw), std::cos(point.yaw - previous.yaw));
    EXPECT_LE(std::abs(point.yaw_rate), config.yaw_max_rate_rad_s + 1e-10);
    EXPECT_LE(
      std::abs(point.yaw_rate - previous.yaw_rate), config.yaw_max_acceleration_rad_s2 * dt + 1e-10
    );
    EXPECT_NEAR(delta, 0.5 * (point.yaw_rate + previous.yaw_rate) * dt, 1e-10);
    for (std::size_t index = 1; index < update.samples.size(); ++index) {
      EXPECT_LE(
        std::abs(update.samples[index].yaw_rate - update.samples[index - 1].yaw_rate),
        config.yaw_max_acceleration_rad_s2 * config.sample_period_seconds + 1e-10
      );
    }
    const auto repeated = generator.update(tick * dt);
    EXPECT_DOUBLE_EQ(repeated.samples.front().yaw, point.yaw);
    EXPECT_DOUBLE_EQ(repeated.samples.front().yaw_rate, point.yaw_rate);
    largest_turn = std::max(largest_turn, std::abs(point.yaw - 0.7));
    completed = completed || update.mission_completed;
    previous = point;
  }
  EXPECT_TRUE(completed);
  EXPECT_GT(largest_turn, 0.2);
  EXPECT_DOUBLE_EQ(previous.yaw_rate, 0.0);
  EXPECT_DOUBLE_EQ(generator.update(41.0).samples.front().yaw, previous.yaw);
  generator.reset();
  state.yaw = -0.9;
  generator.updateVehicleState(state);
  ASSERT_TRUE(generator.start(42.0));
  const auto restarted = generator.update(42.0).samples.front();
  EXPECT_DOUBLE_EQ(restarted.yaw, -0.9);
  EXPECT_DOUBLE_EQ(restarted.yaw_rate, 0.0);
}

TEST(MissionTrajectory, FollowsShortestTurnAcrossPiAndIgnoresPreviewLength) {
  auto mission = makeSingleWaypointMission(20.0, 1.0);
  mission.items.front().waypoint.position_enu[1] = 8.0;
  mpc_controller::mission::MissionTrajectory::Config config;
  config.horizon_seconds = 0.2;
  mpc_controller::mission::MissionTrajectory short_preview(config);
  config.horizon_seconds = 30.0;
  mpc_controller::mission::MissionTrajectory long_preview(config);
  mpc_controller::mission::MissionTrajectory::VehicleState state;
  state.position = {0.0, 0.0, 1.0};
  state.yaw = M_PI - 0.1;
  state.valid = true;
  std::string error;
  for (auto *generator : {&short_preview, &long_preview}) {
    ASSERT_TRUE(generator->setMission(mission, error)) << error;
    generator->updateVehicleState(state);
    ASSERT_TRUE(generator->start(0.0));
  }
  double final_yaw = state.yaw;
  for (int tick = 0; tick <= 1000; ++tick) {
    const auto short_point = short_preview.update(tick * 0.01).samples.front();
    const auto long_point = long_preview.update(tick * 0.01).samples.front();
    EXPECT_DOUBLE_EQ(short_point.yaw, long_point.yaw);
    EXPECT_DOUBLE_EQ(short_point.yaw_rate, long_point.yaw_rate);
    EXPECT_GE(short_point.yaw_rate, -1e-10);
    final_yaw = short_point.yaw;
  }
  const double expected = state.yaw + std::atan2(40.0, 100.0);
  EXPECT_NEAR(
    std::atan2(std::sin(final_yaw - expected), std::cos(final_yaw - expected)), 0.0, 0.03
  );
  EXPECT_LT(final_yaw, 0.0);
}

TEST(MissionTrajectory, RejectsInvalidYawLimits) {
  mpc_controller::mission::MissionTrajectory::Config config;
  config.yaw_max_acceleration_rad_s2 = 0.0;
  mpc_controller::mission::MissionTrajectory generator(config);
  std::string error;
  ASSERT_TRUE(generator.setMission(makeMission(), error));
  EXPECT_FALSE(generator.start(0.0));
}

TEST(MissionTrajectory, UsesConfiguredHoldYawWhenStartedWithoutVehicleState) {
  mpc_controller::mission::MissionTrajectory::Config config;
  config.reference.hold_yaw_rad = 0.8;
  mpc_controller::mission::MissionTrajectory generator(config);
  std::string error;
  ASSERT_TRUE(generator.setMission(makeMission(), error)) << error;
  ASSERT_TRUE(generator.start(0.0));
  const auto update = generator.update(0.0);
  ASSERT_FALSE(update.samples.empty());
  for (const auto &sample : update.samples) {
    EXPECT_DOUBLE_EQ(sample.yaw, 0.8);
    EXPECT_DOUBLE_EQ(sample.yaw_rate, 0.0);
  }
}

TEST(MissionTrajectory, ChangeSettingsApplyOnlyToFollowingWaypoints) {
  auto mission = makeMission();
  mission.defaults.maximum_acceleration_m_s2 = 2.0;
  mission.defaults.maximum_jerk_m_s3 = 4.0;
  mpc_controller::mission::MissionItem change;
  change.type = mpc_controller::mission::ItemType::ChangeSettings;
  change.settings.horizontal_velocity_m_s = 3.0;
  change.settings.maximum_acceleration_m_s2 = 1.0;
  change.settings.maximum_jerk_m_s3 = 2.0;
  mission.items.push_back(change);
  auto second = mission.items[1];
  second.id = "wp2";
  mission.items.push_back(second);
  mpc_controller::mission::MissionItem reset;
  reset.type = mpc_controller::mission::ItemType::ChangeSettings;
  reset.settings.reset_all = true;
  mission.items.push_back(reset);
  auto third = mission.items[1];
  third.id = "wp3";
  mission.items.push_back(third);

  mpc_controller::mission::MissionTrajectory generator({});
  std::string error;
  ASSERT_TRUE(generator.setMission(mission, error)) << error;
  const auto &waypoints = generator.waypoints();
  ASSERT_EQ(waypoints.size(), 4U);
  EXPECT_DOUBLE_EQ(waypoints[1].horizontal_speed, 2.0);
  EXPECT_DOUBLE_EQ(waypoints[2].horizontal_speed, 3.0);
  EXPECT_DOUBLE_EQ(waypoints[2].maximum_acceleration_m_s2, 1.0);
  EXPECT_DOUBLE_EQ(waypoints[2].maximum_jerk_m_s3, 2.0);
  EXPECT_DOUBLE_EQ(waypoints[3].horizontal_speed, 2.0);
  EXPECT_DOUBLE_EQ(waypoints[3].maximum_acceleration_m_s2, 2.0);
  EXPECT_DOUBLE_EQ(waypoints[3].maximum_jerk_m_s3, 4.0);
}

TEST(MissionTrajectory, TrackingLimitsFollowTheAcceptedWaypoint) {
  mpc_controller::mission::Mission mission;
  mission.valid = true;
  mission.defaults.horizontal_velocity_m_s = 2.0;
  mission.defaults.vertical_velocity_m_s = 1.0;
  mission.defaults.maximum_acceleration_m_s2 = 3.0;
  mission.defaults.maximum_jerk_m_s3 = 4.0;

  mpc_controller::mission::MissionItem first;
  first.type = mpc_controller::mission::ItemType::Waypoint;
  first.id = "wp1";
  first.waypoint.position_enu = {1.0, 0.0, 1.0};
  mission.items.push_back(first);

  mpc_controller::mission::MissionItem change;
  change.type = mpc_controller::mission::ItemType::ChangeSettings;
  change.settings.horizontal_velocity_m_s = 3.0;
  change.settings.vertical_velocity_m_s = 2.0;
  change.settings.maximum_acceleration_m_s2 = 1.0;
  change.settings.maximum_jerk_m_s3 = 2.0;
  mission.items.push_back(change);

  auto second = first;
  second.id = "wp2";
  second.waypoint.position_enu = {2.0, 0.0, 1.0};
  mission.items.push_back(second);

  mpc_controller::mission::MissionTrajectory::Config config;
  config.acceptance_radius_m = 0.25;
  config.acceptance_speed_m_s = 1.0;
  mpc_controller::mission::MissionTrajectory generator(config);
  std::string error;
  ASSERT_TRUE(generator.setMission(mission, error)) << error;

  mpc_controller::mission::MissionTrajectory::VehicleState state;
  state.position = {0.0, 0.0, 1.0};
  state.valid = true;
  generator.updateVehicleState(state);
  ASSERT_TRUE(generator.start(0.0));

  auto first_leg = generator.update(0.0);
  ASSERT_FALSE(first_leg.samples.empty());
  EXPECT_DOUBLE_EQ(first_leg.samples.front().max_speed_xy, 2.0);
  EXPECT_DOUBLE_EQ(first_leg.samples.front().max_speed_z, 1.0);
  EXPECT_DOUBLE_EQ(first_leg.samples.front().max_acceleration_xy, 3.0);
  EXPECT_DOUBLE_EQ(first_leg.samples.front().max_acceleration_z, 3.0);
  EXPECT_DOUBLE_EQ(first_leg.samples.front().max_control_rate_xy, 4.0);
  EXPECT_DOUBLE_EQ(first_leg.samples.front().max_control_rate_z, 4.0);

  state.position = {1.0, 0.0, 1.0};
  generator.updateVehicleState(state);
  const auto second_leg = generator.update(100.0);
  ASSERT_TRUE(second_leg.waypoint_reached);
  ASSERT_FALSE(second_leg.samples.empty());
  EXPECT_DOUBLE_EQ(second_leg.samples.front().max_speed_xy, 3.0);
  EXPECT_DOUBLE_EQ(second_leg.samples.front().max_speed_z, 2.0);
  EXPECT_DOUBLE_EQ(second_leg.samples.front().max_acceleration_xy, 1.0);
  EXPECT_DOUBLE_EQ(second_leg.samples.front().max_acceleration_z, 1.0);
  EXPECT_DOUBLE_EQ(second_leg.samples.front().max_control_rate_xy, 2.0);
  EXPECT_DOUBLE_EQ(second_leg.samples.front().max_control_rate_z, 2.0);
}

TEST(MissionTrajectory, DoesNotAdvanceOnElapsedTimeOutsideAcceptance) {
  mpc_controller::mission::MissionTrajectory generator({});
  std::string error;
  ASSERT_TRUE(generator.setMission(makeMission(), error)) << error;

  mpc_controller::mission::MissionTrajectory::VehicleState state;
  state.position = {0.0, 0.0, 1.0};
  state.valid = true;
  generator.updateVehicleState(state);
  ASSERT_TRUE(generator.start(0.0));

  // The old timeout fallback accepted up to acceptance_radius * 2.5, which
  // would incorrectly advance this takeoff at the 6.22 m miss from SITL.
  state.position = {0.0, 0.0, -1.22};
  generator.updateVehicleState(state);
  const auto update = generator.update(4.0);

  EXPECT_FALSE(update.waypoint_reached);
  EXPECT_NEAR(update.distance_to_waypoint_m, 6.22, 1e-12);
  EXPECT_EQ(generator.currentWaypointIndex(), 0U);
}

TEST(MissionTrajectory, RequiresAcceptanceSpeedAndContinuousDwell) {
  mpc_controller::mission::MissionTrajectory::Config config;
  config.acceptance_speed_m_s = 1.0;
  config.acceptance_radius_m = 0.5;
  mpc_controller::mission::MissionTrajectory generator(config);
  std::string error;
  ASSERT_TRUE(generator.setMission(makeSingleWaypointMission(5.0, 1.0, 1.0), error)) << error;

  mpc_controller::mission::MissionTrajectory::VehicleState state;
  state.position = {0.0, 0.0, 1.0};
  state.valid = true;
  generator.updateVehicleState(state);
  ASSERT_TRUE(generator.start(0.0));

  state.position = {5.0, 0.0, 1.0};
  state.velocity = {1.1, 0.0, 0.0};
  generator.updateVehicleState(state);
  EXPECT_FALSE(generator.update(1.0).waypoint_reached);

  state.velocity = {0.0, 0.0, 0.0};
  generator.updateVehicleState(state);
  EXPECT_FALSE(generator.update(2.0).waypoint_reached);
  EXPECT_FALSE(generator.update(2.9).waypoint_reached);

  state.position[0] = 5.6;
  generator.updateVehicleState(state);
  EXPECT_FALSE(generator.update(3.0).waypoint_reached);

  state.position[0] = 5.0;
  generator.updateVehicleState(state);
  EXPECT_FALSE(generator.update(3.5).waypoint_reached);
  EXPECT_TRUE(generator.update(4.5).waypoint_reached);
}

TEST(MissionTrajectory, SpeedViolationDuringDwellRestartsDwell) {
  mpc_controller::mission::MissionTrajectory::Config config;
  config.acceptance_speed_m_s = 1.0;
  config.acceptance_radius_m = 0.5;
  mpc_controller::mission::MissionTrajectory generator(config);
  std::string error;
  ASSERT_TRUE(generator.setMission(makeSingleWaypointMission(5.0, 1.0, 1.0), error)) << error;

  mpc_controller::mission::MissionTrajectory::VehicleState state;
  state.position = {0.0, 0.0, 1.0};
  state.valid = true;
  generator.updateVehicleState(state);
  ASSERT_TRUE(generator.start(0.0));

  state.position = {5.0, 0.0, 1.0};
  generator.updateVehicleState(state);
  EXPECT_FALSE(generator.update(1.0).waypoint_reached);

  state.velocity = {1.1, 0.0, 0.0};
  generator.updateVehicleState(state);
  EXPECT_FALSE(generator.update(1.5).waypoint_reached);

  state.velocity = {0.0, 0.0, 0.0};
  generator.updateVehicleState(state);
  EXPECT_FALSE(generator.update(1.9).waypoint_reached);
  EXPECT_TRUE(generator.update(2.9).waypoint_reached);
}

TEST(MissionTrajectory, DoesNotPreviewSuccessorDuringMeasuredDwell) {
  auto mission = makeMission();
  mpc_controller::mission::MissionItem hold;
  hold.type = mpc_controller::mission::ItemType::Hold;
  hold.hold.duration_seconds = 100.0;
  mission.items.push_back(hold);
  mpc_controller::mission::MissionItem successor;
  successor.type = mpc_controller::mission::ItemType::Waypoint;
  successor.id = "wp2";
  successor.waypoint.position_enu = {8.0, 0.0, 5.0};
  mission.items.push_back(successor);

  mpc_controller::mission::MissionTrajectory::Config config;
  config.horizon_seconds = 2.0;
  config.sample_period_seconds = 0.5;
  config.acceptance_speed_m_s = 1.0;
  mpc_controller::mission::MissionTrajectory generator(config);
  std::string error;
  ASSERT_TRUE(generator.setMission(mission, error)) << error;

  mpc_controller::mission::MissionTrajectory::VehicleState state;
  state.position = {0.0, 0.0, 1.0};
  state.valid = true;
  generator.updateVehicleState(state);
  ASSERT_TRUE(generator.start(0.0));
  state.position = {0.0, 0.0, 5.0};
  generator.updateVehicleState(state);
  ASSERT_TRUE(generator.update(0.0).waypoint_reached);

  ASSERT_FALSE(generator.update(10.0).waypoint_reached);

  state.position = {4.0, 0.0, 5.0};
  generator.updateVehicleState(state);
  ASSERT_FALSE(generator.update(11.0).waypoint_reached);
  const auto update = generator.update(60.0);
  EXPECT_FALSE(update.waypoint_reached);
  ASSERT_FALSE(update.samples.empty());
  for (const auto &sample : update.samples) {
    EXPECT_EQ(sample.position, (std::array<double, 3>{4.0, 0.0, 5.0}));
  }
}

TEST(MissionTrajectory, HoldDurationIsMeasuredDwellNotTravelTime) {
  mpc_controller::mission::MissionTrajectory::Config config;
  config.acceptance_speed_m_s = 1.0;
  config.sample_period_seconds = 0.5;
  config.horizon_seconds = 1.0;
  mpc_controller::mission::MissionTrajectory generator(config);
  std::string error;
  ASSERT_TRUE(generator.setMission(makeSingleWaypointMission(4.0, 1.0, 3.0), error)) << error;

  mpc_controller::mission::MissionTrajectory::VehicleState state;
  state.position = {0.0, 0.0, 1.0};
  state.valid = true;
  generator.updateVehicleState(state);
  ASSERT_TRUE(generator.start(0.0));

  state.position = {4.0, 0.0, 1.0};
  generator.updateVehicleState(state);
  const auto update = generator.update(10.0);
  ASSERT_FALSE(update.waypoint_reached);
  ASSERT_FALSE(update.samples.empty());
  EXPECT_EQ(update.samples.front().position, (std::array<double, 3>{4.0, 0.0, 1.0}));
  EXPECT_EQ(update.samples.front().velocity, (std::array<double, 3>{0.0, 0.0, 0.0}));
}

TEST(MissionTrajectory, CompletionIsOneShotAndFinalHoldIsRetained) {
  mpc_controller::mission::MissionTrajectory generator({});
  std::string error;
  ASSERT_TRUE(generator.setMission(makeSingleWaypointMission(5.0, 1.0), error)) << error;

  mpc_controller::mission::MissionTrajectory::VehicleState state;
  state.position = {0.0, 0.0, 1.0};
  state.valid = true;
  generator.updateVehicleState(state);
  ASSERT_TRUE(generator.start(0.0));
  state.position = {5.0, 0.0, 1.0};
  generator.updateVehicleState(state);

  const auto accepted = generator.update(1.0);
  ASSERT_TRUE(accepted.waypoint_reached);
  EXPECT_FALSE(accepted.mission_completed);
  const auto completed = generator.update(100.0);
  ASSERT_TRUE(completed.mission_completed);
  ASSERT_FALSE(completed.samples.empty());
  EXPECT_EQ(completed.samples.front().position, (std::array<double, 3>{5.0, 0.0, 1.0}));
  EXPECT_DOUBLE_EQ(completed.samples.front().max_speed_xy, 2.0);
  EXPECT_DOUBLE_EQ(completed.samples.front().max_speed_z, 1.0);
  EXPECT_DOUBLE_EQ(completed.samples.front().max_acceleration_xy, 0.0);
  EXPECT_DOUBLE_EQ(completed.samples.front().max_control_rate_xy, 0.0);

  const auto repeated = generator.update(101.0);
  EXPECT_FALSE(repeated.mission_completed);
  ASSERT_FALSE(repeated.samples.empty());
  EXPECT_EQ(repeated.samples.front().position, (std::array<double, 3>{5.0, 0.0, 1.0}));
  EXPECT_DOUBLE_EQ(repeated.samples.front().max_speed_xy, 2.0);

  generator.reset();
  const auto reset = generator.update(3.0);
  ASSERT_FALSE(reset.samples.empty());
  EXPECT_DOUBLE_EQ(reset.samples.front().max_speed_xy, 0.0);
  EXPECT_DOUBLE_EQ(reset.samples.front().max_speed_z, 0.0);
}

TEST(MissionTrajectory, LandingAcceptanceIsTypedNotAltitudeBased) {
  mpc_controller::mission::MissionTrajectory::Config config;
  config.acceptance_radius_m = 1.0;
  config.acceptance_speed_m_s = 1.0;

  mpc_controller::mission::MissionTrajectory normal(config);
  std::string error;
  ASSERT_TRUE(normal.setMission(makeSingleWaypointMission(0.5, 0.0), error)) << error;
  mpc_controller::mission::MissionTrajectory::VehicleState state;
  state.position = {0.0, 0.0, 1.0};
  state.valid = true;
  normal.updateVehicleState(state);
  ASSERT_TRUE(normal.start(0.0));
  state.position = {0.5, 0.0, 0.0};
  normal.updateVehicleState(state);
  EXPECT_TRUE(normal.update(1.0).waypoint_reached);

  mpc_controller::mission::MissionTrajectory landing(config);
  ASSERT_TRUE(landing.setMission(
    makeSingleWaypointMission(0.5, 0.0, 0.0, mpc_controller::mission::ItemType::Land), error
  )) << error;
  state.position = {0.0, 0.0, 1.0};
  landing.updateVehicleState(state);
  ASSERT_TRUE(landing.start(0.0));
  state.position = {0.5, 0.0, 0.0};
  landing.updateVehicleState(state);
  EXPECT_FALSE(landing.update(1.0).waypoint_reached);
}

TEST(MissionTrajectory, FlyThroughAcceptanceKeepsReferenceStateContinuous) {
  mpc_controller::mission::MissionTrajectory::Config config;
  config.acceptance_radius_m = 0.5;
  config.acceptance_speed_m_s = 0.5;
  config.horizon_seconds = 0.1;
  config.sample_period_seconds = 0.1;
  mpc_controller::mission::MissionTrajectory generator(config);
  std::string error;
  ASSERT_TRUE(generator.setMission(makeFlyThroughMission(), error)) << error;

  mpc_controller::mission::MissionTrajectory::VehicleState state;
  state.position = {0.0, 0.0, 1.0};
  state.valid = true;
  generator.updateVehicleState(state);
  ASSERT_TRUE(generator.start(0.0));

  const auto before_acceptance = generator.update(1.0);
  ASSERT_FALSE(before_acceptance.samples.empty());
  const auto reference_before = before_acceptance.samples.front();

  state.position = {4.0, 0.0, 1.0};
  state.velocity = {3.0, 0.0, 0.0};
  generator.updateVehicleState(state);
  const auto after_acceptance = generator.update(1.0);
  ASSERT_TRUE(after_acceptance.waypoint_reached);
  ASSERT_FALSE(after_acceptance.samples.empty());
  const auto &reference_after = after_acceptance.samples.front();

  for (std::size_t axis = 0; axis < 3U; ++axis) {
    EXPECT_NEAR(reference_after.position[axis], reference_before.position[axis], 1.0e-9);
    EXPECT_NEAR(reference_after.velocity[axis], reference_before.velocity[axis], 1.0e-9);
    EXPECT_NEAR(reference_after.acceleration[axis], reference_before.acceleration[axis], 1.0e-9);
  }

  // Observe the first update after the transition commits.  The exact
  // curve duration is intentionally an implementation detail, so do not
  // sample at an arbitrary late timestamp where the successor may already
  // have reached its endpoint.
  auto at_shared_knot = after_acceptance;
  double observation_time = 1.01;
  while (generator.currentWaypointIndex() == 0U && observation_time < 100.0) {
    at_shared_knot = generator.update(observation_time);
    observation_time += 0.01;
  }
  ASSERT_FALSE(at_shared_knot.mission_completed);
  ASSERT_EQ(generator.currentWaypointIndex(), 1U);
  ASSERT_FALSE(at_shared_knot.samples.empty());
  EXPECT_NEAR(at_shared_knot.samples.front().position[0], 4.0, 1.0e-9);
  EXPECT_NEAR(at_shared_knot.samples.front().position[1], 0.0, 1.0e-9);
  EXPECT_NEAR(at_shared_knot.samples.front().position[2], 1.0, 1.0e-9);
  EXPECT_GT(
    std::hypot(
      at_shared_knot.samples.front().velocity[0], at_shared_knot.samples.front().velocity[1]
    ),
    1.0e-6
  );
}

TEST(MissionTrajectory, DoesNotAdvanceWhenCrossingPlaneFarFromWaypoint) {
  mpc_controller::mission::MissionTrajectory generator({});
  std::string error;
  ASSERT_TRUE(generator.setMission(makeMission(), error)) << error;

  mpc_controller::mission::MissionTrajectory::VehicleState state;
  state.position = {0.0, 0.0, 1.0};
  state.valid = true;
  generator.updateVehicleState(state);
  ASSERT_TRUE(generator.start(0.0));

  // Enter the first waypoint legitimately.
  state.position = {0.0, 0.0, 5.0};
  generator.updateVehicleState(state);
  ASSERT_TRUE(generator.update(4.0).waypoint_reached);
  ASSERT_FALSE(generator.update(100.0).waypoint_reached);
  ASSERT_EQ(generator.currentWaypointIndex(), 1U);

  // This sample is beyond wp1's finish plane but 5 m laterally away.  It
  // must remain on wp1 instead of cutting directly to the next curve.
  state.position = {5.0, 5.0, 5.0};
  generator.updateVehicleState(state);
  const auto update = generator.update(101.0);

  EXPECT_TRUE(update.crossed_finish_plane);
  EXPECT_GT(update.distance_to_waypoint_m, 2.5);
  EXPECT_FALSE(update.waypoint_reached);
  EXPECT_EQ(generator.currentWaypointIndex(), 1U);
}

TEST(MissionTrajectory, DoesNotPreviewAnUnacceptedSuccessorWaypoint) {
  mpc_controller::mission::MissionTrajectory::Config config;
  config.reference.hold_position = {0.0, 0.0, 1.0};
  config.horizon_seconds = 5.0;
  config.sample_period_seconds = 1.0;
  mpc_controller::mission::MissionTrajectory generator(config);
  std::string error;
  ASSERT_TRUE(generator.setMission(makeTwoWaypointMission(), error)) << error;

  mpc_controller::mission::MissionTrajectory::VehicleState state;
  state.position = {0.0, 0.0, 1.0};
  state.valid = true;
  generator.updateVehicleState(state);
  ASSERT_TRUE(generator.start(0.0));

  // Enter wp1 legitimately.  Keep the measured vehicle far from wp1 so it
  // cannot advance to wp2 even after wp1's nominal two-second leg duration.
  state.position = {0.0, 0.0, 5.0};
  generator.updateVehicleState(state);
  ASSERT_TRUE(generator.update(4.0).waypoint_reached);
  ASSERT_EQ(generator.currentWaypointIndex(), 0U);
  ASSERT_FALSE(generator.update(100.0).waypoint_reached);
  ASSERT_EQ(generator.currentWaypointIndex(), 1U);

  state.position = {0.0, 0.0, 5.0};
  generator.updateVehicleState(state);
  const auto update = generator.update(101.0);

  ASSERT_FALSE(update.waypoint_reached);
  ASSERT_EQ(generator.currentWaypointIndex(), 1U);
  ASSERT_FALSE(update.samples.empty());
  bool saw_fly_through_velocity = false;
  for (const auto &sample : update.samples) {
    const double successor_distance = std::sqrt(
      (sample.position[0] - 8.0) * (sample.position[0] - 8.0) +
      (sample.position[1] + 6.0) * (sample.position[1] + 6.0) +
      (sample.position[2] - 5.0) * (sample.position[2] - 5.0)
    );
    EXPECT_GT(successor_distance, 2.0);
    saw_fly_through_velocity =
      saw_fly_through_velocity || std::hypot(sample.velocity[0], sample.velocity[1]) > 1.0e-6;
  }
  EXPECT_TRUE(saw_fly_through_velocity);

  const auto captured = generator.update(200.0);
  ASSERT_FALSE(captured.waypoint_reached);
  for (const auto &sample : captured.samples) {
    EXPECT_EQ(sample.position, (std::array<double, 3>{4.0, 0.0, 5.0}));
    EXPECT_EQ(sample.velocity, (std::array<double, 3>{0.0, 0.0, 0.0}));
    EXPECT_EQ(sample.acceleration, (std::array<double, 3>{0.0, 0.0, 0.0}));
  }
}

TEST(MissionTrajectory, KeepsSlalomSuccessorFeasibleAfterFlyThroughKnot) {
  mpc_controller::mission::Mission mission;
  mission.valid = true;
  mission.defaults.horizontal_velocity_m_s = 18.0;
  mission.defaults.vertical_velocity_m_s = 1.5;

  mpc_controller::mission::MissionItem takeoff;
  takeoff.type = mpc_controller::mission::ItemType::Takeoff;
  takeoff.id = "takeoff";
  takeoff.waypoint.position_enu[2] = 10.0;
  mission.items.push_back(takeoff);

  for (const auto &[id, position] :
       {std::pair<const char *, std::array<double, 3>>{"wp_start", {0.0, 0.0, 10.0}},
        std::pair<const char *, std::array<double, 3>>{"wp_left", {15.0, 8.0, 10.0}},
        std::pair<const char *, std::array<double, 3>>{"wp_right", {30.0, -8.0, 12.0}}}) {
    mpc_controller::mission::MissionItem waypoint;
    waypoint.type = mpc_controller::mission::ItemType::Waypoint;
    waypoint.id = id;
    waypoint.waypoint.position_enu = position;
    mission.items.push_back(waypoint);
  }

  mpc_controller::mission::MissionTrajectory::Config config;
  config.reference.hold_position = {-0.1975, 0.0622, 2.7424};
  config.acceptance_radius_m = 2.5;
  config.acceptance_speed_m_s = 2.0;
  config.planner_max_speed_xy_m_s = 18.0;
  config.planner_max_speed_z_m_s = 3.0;
  config.planner_max_acceleration_xy_m_s2 = 6.0;
  config.planner_max_acceleration_z_m_s2 = 5.0;
  config.planner_max_jerk_xy_m_s3 = 8.0;
  config.planner_max_jerk_z_m_s3 = 4.0;
  mpc_controller::mission::MissionTrajectory generator(config);
  std::string error;
  ASSERT_TRUE(generator.setMission(mission, error)) << error;

  mpc_controller::mission::MissionTrajectory::VehicleState state;
  state.position = config.reference.hold_position;
  state.valid = true;
  generator.updateVehicleState(state);
  ASSERT_TRUE(generator.start(0.0));

  for (int step = 0; step <= 500; ++step) {
    const double time = step * 0.1;
    state.position = time < 13.0 ? std::array<double, 3>{-0.1975, 0.0622, 10.0}
                                 : std::array<double, 3>{0.0, 0.0, 10.0};
    generator.updateVehicleState(state);
    generator.update(time);
    if (generator.currentWaypointIndex() >= 2U) {
      break;
    }
  }

  EXPECT_TRUE(generator.active());
  EXPECT_EQ(generator.currentWaypointIndex(), 2U);
}

TEST(MissionTrajectory, RtlReturnsToMissionStartAtMissionAltitude) {
  mpc_controller::mission::MissionTrajectory generator({});
  std::string error;
  ASSERT_TRUE(generator.setMission(makeReturnMission(), error)) << error;

  mpc_controller::mission::MissionTrajectory::VehicleState state;
  state.position = {2.0, -3.0, 2.0};
  state.valid = true;
  generator.updateVehicleState(state);
  ASSERT_TRUE(generator.start(0.0));

  ASSERT_EQ(generator.waypoints().back().id, "return_home");
  EXPECT_EQ(generator.waypoints().back().position, (std::array<double, 3>{2.0, -3.0, 5.0}));

  state.position = {40.0, 50.0, 5.0};
  generator.updateVehicleState(state);
  EXPECT_EQ(generator.waypoints().back().position, (std::array<double, 3>{2.0, -3.0, 5.0}));
}

TEST(MissionTrajectory, RtlRebindsWhenMissionIsRestarted) {
  mpc_controller::mission::MissionTrajectory generator({});
  std::string error;
  ASSERT_TRUE(generator.setMission(makeReturnMission(), error)) << error;

  mpc_controller::mission::MissionTrajectory::VehicleState state;
  state.position = {1.0, 2.0, 5.0};
  state.valid = true;
  generator.updateVehicleState(state);
  ASSERT_TRUE(generator.start(0.0));

  state.position = {-4.0, 6.0, 5.0};
  generator.updateVehicleState(state);
  ASSERT_TRUE(generator.start(10.0));
  EXPECT_EQ(generator.waypoints().back().position, (std::array<double, 3>{-4.0, 6.0, 5.0}));
}

TEST(MissionTrajectory, RejectsNonTerminalRtl) {
  auto mission = makeReturnMission();
  mpc_controller::mission::MissionItem waypoint;
  waypoint.type = mpc_controller::mission::ItemType::Waypoint;
  waypoint.id = "after_rtl";
  waypoint.waypoint.position_enu = {10.0, 0.0, 5.0};
  mission.items.push_back(waypoint);

  mpc_controller::mission::MissionTrajectory generator({});
  std::string error;
  EXPECT_FALSE(generator.setMission(mission, error));
  EXPECT_EQ(error, "rtl must be the final mission item");
  EXPECT_TRUE(generator.waypoints().empty());
}

TEST(MissionTrajectory, RejectsRtlWithoutPrecedingWaypoint) {
  mpc_controller::mission::Mission mission;
  mission.valid = true;
  mpc_controller::mission::MissionItem rtl;
  rtl.type = mpc_controller::mission::ItemType::Rtl;
  mission.items.push_back(rtl);

  mpc_controller::mission::MissionTrajectory generator({});
  std::string error;
  EXPECT_FALSE(generator.setMission(mission, error));
  EXPECT_EQ(error, "rtl requires a preceding executable waypoint");
  EXPECT_TRUE(generator.waypoints().empty());
}

}  // namespace
