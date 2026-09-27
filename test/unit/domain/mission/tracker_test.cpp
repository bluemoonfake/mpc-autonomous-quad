#include <gtest/gtest.h>

#include "trajectory/mission_tracker.hpp"

namespace {

using mpc_controller::mission::MissionProgressTracker;

MissionProgressTracker::Target target(const char *id, double x, double hold = 0.0) {
  MissionProgressTracker::Target output;
  output.id = id;
  output.position = {x, 0.0, 1.0};
  output.acceptance_radius_m = 0.5;
  output.hold_duration_s = hold;
  output.max_heading_rate_rad_s = 1.0;
  return output;
}

MissionProgressTracker::VehicleState state(double x, double speed = 0.0) {
  MissionProgressTracker::VehicleState output;
  output.position = {x, 0.0, 1.0};
  output.velocity = {speed, 0.0, 0.0};
  return output;
}

TEST(MissionProgressTracker, RequiresPositionAndSpeedBeforeDwell) {
  MissionProgressTracker tracker(0.5);
  ASSERT_TRUE(tracker.load({target("wp1", 5.0, 1.0)}, state(0.0)));

  EXPECT_FALSE(tracker.update(state(5.0, 0.6), 1.0).target_accepted);
  EXPECT_FALSE(tracker.update(state(5.0), 1.0).target_accepted);
  EXPECT_FALSE(tracker.update(state(5.0), 1.9).target_accepted);
  EXPECT_TRUE(tracker.update(state(5.0), 2.0).target_accepted);
}

TEST(MissionProgressTracker, LeavingAcceptanceRegionResetsDwell) {
  MissionProgressTracker tracker(0.5);
  ASSERT_TRUE(tracker.load({target("wp1", 5.0, 1.0)}, state(0.0)));

  EXPECT_FALSE(tracker.update(state(5.0), 1.0).target_accepted);
  EXPECT_FALSE(tracker.update(state(5.6), 1.5).target_accepted);
  EXPECT_FALSE(tracker.update(state(5.0), 1.9).target_accepted);
  EXPECT_TRUE(tracker.update(state(5.0), 2.9).target_accepted);
}

TEST(MissionProgressTracker, ExposesSuccessorOnlyAfterMeasuredAcceptance) {
  MissionProgressTracker tracker(0.5);
  ASSERT_TRUE(tracker.load({target("wp1", 5.0), target("wp2", 10.0)}, state(0.0)));

  auto first = tracker.update(state(5.0), 1.0);
  ASSERT_TRUE(first.target_accepted);
  EXPECT_EQ(first.reached_index, 0U);
  EXPECT_EQ(first.goal.target.id, "wp2");
  EXPECT_EQ(first.goal.index, 1U);

  auto second = tracker.update(state(10.0), 2.0);
  EXPECT_TRUE(second.target_accepted);
  EXPECT_TRUE(second.completed_now);
  EXPECT_TRUE(second.completed);
}

TEST(MissionProgressTracker, FlyThroughWaypointDoesNotRequireStopSpeed) {
  auto fly_through = target("wp1", 5.0);
  fly_through.acceptance_policy = mpc_controller::mission::AcceptancePolicy::FlyThrough;
  MissionProgressTracker tracker(0.5);
  ASSERT_TRUE(tracker.load({fly_through, target("wp2", 10.0)}, state(0.0)));

  const auto update = tracker.update(state(5.0, 2.0), 1.0);
  EXPECT_TRUE(update.target_accepted);
  EXPECT_EQ(update.reached_index, 0U);
  EXPECT_EQ(update.goal.target.id, "wp2");
}

TEST(MissionProgressTracker, CompletionIsOneShotAndFinalGoalIsRetained) {
  MissionProgressTracker tracker(0.5);
  ASSERT_TRUE(tracker.load({target("wp1", 5.0)}, state(0.0)));

  const auto completed = tracker.update(state(5.0), 1.0);
  ASSERT_TRUE(completed.completed_now);
  EXPECT_TRUE(completed.completed);
  EXPECT_EQ(completed.goal.target.id, "wp1");

  const auto repeated = tracker.update(state(5.0), 2.0);
  EXPECT_FALSE(repeated.completed_now);
  EXPECT_TRUE(repeated.completed);
  EXPECT_EQ(repeated.goal.target.id, "wp1");
}

}  // namespace
