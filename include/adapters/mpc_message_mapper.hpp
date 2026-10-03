#pragma once

#include <cstddef>
#include <cstdint>
#include <utility>

#include <builtin_interfaces/msg/duration.hpp>
#include <std_msgs/msg/header.hpp>

#include "mpc_controller/msg/mpc_translational_output.hpp"
#include "mpc_controller/msg/reference_trajectory.hpp"
#include "safety/control_runtime.hpp"

namespace mpc_controller::ros_adapter {

// Convert a ROS duration into seconds for the core reference representation.
inline double durationSeconds(const builtin_interfaces::msg::Duration &duration) noexcept {
  return static_cast<double>(duration.sec) + static_cast<double>(duration.nanosec) * 1.0e-9;
}

// Validate and convert a ROS reference message into the controller's core type.
inline bool toValidatedReference(
  const mpc_controller::msg::ReferenceTrajectory &message,
  translational::ValidatedTrajectory &output
) {
  translational::ReferenceTrajectoryData converted;
  converted.header_time_seconds = static_cast<double>(message.header.stamp.sec) +
                                  static_cast<double>(message.header.stamp.nanosec) * 1.0e-9;
  converted.hold_after_end = message.hold_after_end;
  converted.limits.max_speed_xy = message.max_speed_xy;
  converted.limits.max_speed_z = message.max_speed_z;
  converted.limits.max_acceleration_xy = message.max_acceleration_xy;
  converted.limits.max_acceleration_z = message.max_acceleration_z;
  converted.limits.max_control_rate_xy = message.max_control_rate_xy;
  converted.limits.max_control_rate_z = message.max_control_rate_z;
  converted.points.reserve(message.points.size());
  for (const auto &input : message.points) {
    translational::ReferencePoint point;
    point.time_from_start = durationSeconds(input.time_from_start);
    point.position = input.position;
    point.velocity = input.velocity;
    point.acceleration = input.acceleration;
    point.yaw = input.yaw;
    point.yaw_rate = input.yaw_rate;
    converted.points.push_back(point);
  }
  return output.assign(std::move(converted));
}

// Values needed to serialize one control result without copying core state.
struct MpcOutputContext final {
  const std_msgs::msg::Header &header;
  std::uint64_t trajectory_id;
  std::uint64_t sequence;
  const translational::MeasuredState &measured;
  const translational::ReferencePoint &current_reference;
  const translational::ReferencePoint &sampled_reference;
  std::uint64_t measured_position_timestamp_sample_us;
  std::uint64_t measured_state_publish_timestamp_ns;
  const application::ControlOutput &control;
};

// Map solver results and a sampled reference to the diagnostic ROS message.
inline mpc_controller::msg::MpcTranslationalOutput toMpcOutputMessage(
  const MpcOutputContext &context
) {
  using Message = mpc_controller::msg::MpcTranslationalOutput;
  const auto &result = context.control.result;

  Message output;
  output.header = context.header;
  output.trajectory_id = context.trajectory_id;
  output.sequence = context.sequence;
  output.measured_position_timestamp_sample_us = context.measured_position_timestamp_sample_us;
  output.measured_state_publish_timestamp_ns = context.measured_state_publish_timestamp_ns;
  output.measured_position = context.measured.position;
  output.measured_velocity = context.measured.velocity;
  output.measured_acceleration = context.measured.acceleration;
  output.current_reference_position = context.current_reference.position;
  output.current_reference_velocity = context.current_reference.velocity;
  output.current_reference_acceleration = context.current_reference.acceleration;
  output.first_reference_offset_seconds =
    context.sampled_reference.time_from_start - context.current_reference.time_from_start;
  output.sampled_reference_position = context.sampled_reference.position;
  output.sampled_reference_velocity = context.sampled_reference.velocity;
  output.sampled_reference_acceleration = context.sampled_reference.acceleration;
  output.first_predicted_acceleration = result.first_predicted_acceleration;
  output.control_input = context.control.command;
  output.solve_time_seconds = result.solve_time_seconds;
  output.solver_deadline_missed = result.deadline_missed;
  output.failure_reason = static_cast<std::uint8_t>(result.failure_reason);
  output.coupled_solver_ran = result.coupled_solver_ran;
  output.coupled_solver_valid = result.coupled.valid;
  output.coupled_control_active = result.coupled_control_active;
  output.coupled_solver_iterations = result.coupled.iterations;
  output.coupled_solver_status = static_cast<std::uint8_t>(result.coupled.status);
  output.coupled_primal_residual = result.coupled.primal_residual;
  output.coupled_dual_residual = result.coupled.dual_residual;
  output.coupled_primal_tolerance = result.coupled.primal_tolerance;
  output.coupled_dual_tolerance = result.coupled.dual_tolerance;
  output.coupled_max_constraint_violation = result.coupled.max_constraint_violation;
  output.coupled_max_speed_xy = result.coupled.max_predicted_speed_xy;
  output.coupled_max_acceleration_xy = result.coupled.max_predicted_acceleration_xy;
  output.coupled_max_tilt_rad = result.coupled.max_predicted_tilt_rad;
  output.coupled_max_collective_specific_force_m_s2 =
    result.coupled.max_predicted_collective_specific_force_m_s2;
  output.coupled_solve_time_seconds = result.coupled_solve_time_seconds;
  output.problem_update_seconds = result.problem_update_seconds;
  output.vector_copy_seconds = result.vector_copy_seconds;
  output.warm_start_seconds = result.warm_start_seconds;
  output.warm_start_prepare_seconds = result.warm_start_prepare_seconds;
  output.solve_seconds = result.solve_seconds;
  output.result_postprocess_seconds = result.result_postprocess_seconds;
  output.remaining_budget_seconds = result.remaining_budget_seconds;
  output.coupled_solve_cpu_seconds = result.coupled_solve_cpu_seconds;
  output.warm_start_cpu_seconds = result.warm_start_cpu_seconds;
  output.solve_cpu_seconds = result.solve_cpu_seconds;
  output.recovery_command_active = context.control.recovery_active;
  output.valid = result.valid;

  if (result.valid) {
    constexpr std::size_t values_per_step = translational::kAxisCount * translational::kStateSize;
    output.predicted_states.resize(translational::kHorizonLength * values_per_step);
    for (std::size_t step = 0; step < translational::kHorizonLength; ++step) {
      for (std::size_t axis = 0; axis < translational::kAxisCount; ++axis) {
        for (std::size_t state = 0; state < translational::kStateSize; ++state) {
          output
            .predicted_states[step * values_per_step + axis * translational::kStateSize + state] =
            result.coupled.prediction[step](translational::kAxisCount * state + axis);
        }
      }
    }
  }
  return output;
}

}  // namespace mpc_controller::ros_adapter
