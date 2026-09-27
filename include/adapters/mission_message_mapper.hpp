#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include <builtin_interfaces/msg/duration.hpp>
#include <std_msgs/msg/header.hpp>

#include "mpc_controller/msg/reference_trajectory.hpp"
#include "mpc_controller/msg/trajectory_point.hpp"
#include "trajectory/trajectory_generator.hpp"

namespace mpc_controller::ros_adapter {

// Convert an unsigned sample offset to a normalized ROS duration.
inline builtin_interfaces::msg::Duration durationMessage(std::uint64_t nanoseconds) noexcept {
  builtin_interfaces::msg::Duration duration;
  duration.sec = static_cast<std::int32_t>(nanoseconds / 1000000000ULL);
  duration.nanosec = static_cast<std::uint32_t>(nanoseconds % 1000000000ULL);
  return duration;
}

struct ReferenceMessageContext final {
  const std_msgs::msg::Header &header;
  std::uint64_t trajectory_id;
  double sample_period_seconds;
};

// Serialize generated trajectory samples as the timed ROS reference message.
inline mpc_controller::msg::ReferenceTrajectory toReferenceMessage(
  const mission::MissionTrajectory::Update &update, const ReferenceMessageContext &context
) {
  using Message = mpc_controller::msg::ReferenceTrajectory;
  using PointMessage = mpc_controller::msg::TrajectoryPoint;

  Message message;
  message.header = context.header;
  message.trajectory_id = context.trajectory_id;
  message.hold_after_end = true;
  if (!update.samples.empty()) {
    const auto &limits = update.samples.front();
    message.max_speed_xy = limits.max_speed_xy;
    message.max_speed_z = limits.max_speed_z;
    message.max_acceleration_xy = limits.max_acceleration_xy;
    message.max_acceleration_z = limits.max_acceleration_z;
    message.max_control_rate_xy = limits.max_control_rate_xy;
    message.max_control_rate_z = limits.max_control_rate_z;
  }

  message.points.reserve(update.samples.size());
  const auto sample_period_nanoseconds =
    static_cast<std::uint64_t>(context.sample_period_seconds * 1.0e9);
  for (std::size_t index = 0; index < update.samples.size(); ++index) {
    const auto &sample = update.samples[index];
    PointMessage point;
    point.time_from_start = durationMessage(index * sample_period_nanoseconds);
    point.position = sample.position;
    point.velocity = sample.velocity;
    point.acceleration = sample.acceleration;
    point.yaw = sample.yaw;
    point.yaw_rate = sample.yaw_rate;
    message.points.push_back(point);
  }
  return message;
}

}  // namespace mpc_controller::ros_adapter
