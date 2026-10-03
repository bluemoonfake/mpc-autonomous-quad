#include "adapters/mpc_message_mapper.hpp"

#include <array>
#include <cstddef>

#include <gtest/gtest.h>

#include "adapters/mission_message_mapper.hpp"
#include "mpc_controller/msg/trajectory_point.hpp"

namespace {

TEST(MpcMessageMapper, ConvertsReferenceMessageToValidatedTrajectory) {
  mpc_controller::msg::ReferenceTrajectory message;
  message.header.stamp.sec = 12;
  message.header.stamp.nanosec = 500000000U;
  message.hold_after_end = true;
  message.max_speed_xy = 8.0;
  message.max_speed_z = 2.0;

  mpc_controller::msg::TrajectoryPoint point;
  point.time_from_start.nanosec = 250000000U;
  point.position = {1.0, 2.0, 3.0};
  point.velocity = {4.0, 5.0, 6.0};
  point.acceleration = {7.0, 8.0, 9.0};
  point.yaw = 0.4;
  point.yaw_rate = 0.2;
  message.points.push_back(point);

  mpc_controller::translational::ValidatedTrajectory output;
  ASSERT_TRUE(mpc_controller::ros_adapter::toValidatedReference(message, output));
  ASSERT_TRUE(output.valid());
  EXPECT_DOUBLE_EQ(output.get().header_time_seconds, 12.5);
  EXPECT_TRUE(output.get().hold_after_end);
  ASSERT_EQ(output.get().points.size(), 1U);
  EXPECT_DOUBLE_EQ(output.get().points.front().time_from_start, 0.25);
  EXPECT_EQ(output.get().points.front().position, (std::array<double, 3>{1.0, 2.0, 3.0}));
  EXPECT_DOUBLE_EQ(output.get().points.front().yaw_rate, 0.2);
}

TEST(MpcMessageMapper, MapsSolverDiagnosticsAndPredictionToRosMessage) {
  std_msgs::msg::Header header;
  header.frame_id = "map";
  mpc_controller::translational::MeasuredState measured;
  measured.position = {1.0, 2.0, 3.0};
  mpc_controller::translational::ReferencePoint reference;
  mpc_controller::translational::ReferencePoint current_reference;
  current_reference.position = {2.0, 3.0, 4.0};
  current_reference.time_from_start = 0.5;
  reference.position = {4.0, 5.0, 6.0};
  reference.time_from_start = 0.7;
  mpc_controller::application::ControlOutput control;
  control.result.valid = true;
  control.result.solve_time_seconds = 0.003;
  control.result.coupled.prediction[0] << 0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0;
  control.command = {0.1, 0.2, 0.3};

  const auto output = mpc_controller::ros_adapter::toMpcOutputMessage(
    {header, 9U, 10U, measured, current_reference, reference, 123U, 456U, control}
  );

  EXPECT_EQ(output.header.frame_id, "map");
  EXPECT_EQ(output.trajectory_id, 9U);
  EXPECT_EQ(output.sequence, 10U);
  EXPECT_EQ(output.measured_position, (std::array<double, 3>{1.0, 2.0, 3.0}));
  EXPECT_EQ(output.sampled_reference_position, (std::array<double, 3>{4.0, 5.0, 6.0}));
  EXPECT_EQ(output.current_reference_position, (std::array<double, 3>{2.0, 3.0, 4.0}));
  EXPECT_NEAR(output.first_reference_offset_seconds, 0.2, 1.0e-12);
  EXPECT_EQ(output.measured_position_timestamp_sample_us, 123U);
  EXPECT_EQ(output.control_input, (std::array<double, 3>{0.1, 0.2, 0.3}));
  EXPECT_DOUBLE_EQ(output.solve_time_seconds, 0.003);
  EXPECT_TRUE(output.valid);
  ASSERT_EQ(
    output.predicted_states.size(),
    mpc_controller::translational::kHorizonLength * mpc_controller::translational::kAxisCount *
      mpc_controller::translational::kStateSize
  );
  EXPECT_EQ(output.predicted_states[0], 0.0);
  EXPECT_EQ(output.predicted_states[1], 3.0);
  EXPECT_EQ(output.predicted_states[2], 6.0);
  EXPECT_EQ(output.predicted_states[3], 1.0);
}

TEST(MissionMessageMapper, MapsTrajectorySamplesAndConfiguredLimits) {
  mpc_controller::mission::MissionTrajectory::Update update;
  mpc_controller::mission::TrajectorySample first_sample;
  first_sample.position = {1.0, 2.0, 3.0};
  first_sample.velocity = {4.0, 5.0, 6.0};
  first_sample.acceleration = {7.0, 8.0, 9.0};
  first_sample.yaw = 0.5;
  first_sample.yaw_rate = 0.1;
  first_sample.max_speed_xy = 18.0;
  first_sample.max_speed_z = 2.5;
  mpc_controller::mission::TrajectorySample second_sample;
  second_sample.position = {2.0, 3.0, 4.0};
  update.samples = {first_sample, second_sample};

  std_msgs::msg::Header header;
  header.frame_id = "map";
  const auto message = mpc_controller::ros_adapter::toReferenceMessage(update, {header, 11U, 0.2});

  EXPECT_EQ(message.header.frame_id, "map");
  EXPECT_EQ(message.trajectory_id, 11U);
  EXPECT_TRUE(message.hold_after_end);
  EXPECT_DOUBLE_EQ(message.max_speed_xy, 18.0);
  EXPECT_DOUBLE_EQ(message.max_speed_z, 2.5);
  ASSERT_EQ(message.points.size(), 2U);
  EXPECT_EQ(message.points[0].position, (std::array<double, 3>{1.0, 2.0, 3.0}));
  EXPECT_DOUBLE_EQ(message.points[0].yaw_rate, 0.1);
  EXPECT_EQ(message.points[1].time_from_start.sec, 0);
  EXPECT_EQ(message.points[1].time_from_start.nanosec, 200000000U);
}

}  // namespace
