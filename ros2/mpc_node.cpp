#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/header.hpp>

#include "adapters/geometry_mapper.hpp"
#include "adapters/mpc_message_mapper.hpp"
#include "estimation/gazebo_rotor_disturbance.hpp"
#include "estimation/state_admission.hpp"
#include "mpc_controller/msg/force_attitude_setpoint.hpp"
#include "mpc_controller/msg/mpc_translational_output.hpp"
#include "mpc_controller/msg/reference_trajectory.hpp"
#include "mpc_controller/msg/vehicle_state.hpp"
#include "safety/control_runtime.hpp"
#include "safety/input_timing.hpp"

class MpcControllerNode final : public rclcpp::Node {
public:
  MpcControllerNode() : Node("mpc_controller_node") {
    // Parameters are split into solver/model limits, acceleration validation,
    // recovery braking, and force-to-attitude mapping.
    declareAndGet("update_rate_hz", update_rate_hz_);
    declareAndGet("reference_timeout_seconds", reference_timeout_seconds_);
    declareAndGet("state_timeout_seconds", state_timeout_seconds_);
    declareAndGet("ros_time_jump_tolerance_seconds", ros_time_jump_tolerance_seconds_);
    declareAndGet("strict_validation", strict_validation_);
    declareAndGet("output_frame_id", output_frame_id_);
    declareAndGet("dt_first", config_.dt_first);
    declareAndGet("dt_later", config_.dt_later);
    declareAndGet("solver_deadline_seconds", config_.solver_deadline_seconds);
    declareAndGet("max_iterations", config_.max_iterations);
    declareAndGet("solver_absolute_tolerance", config_.solver_absolute_tolerance);
    declareAndGet("solver_relative_tolerance", config_.solver_relative_tolerance);
    declareAndGet("jerk_weight_xy", config_.jerk_weight_xy);
    declareAndGet("jerk_rate_weight_xy", config_.jerk_rate_weight_xy);
    declareAndGet("jerk_weight_z", config_.jerk_weight_z);
    declareAndGet("jerk_rate_weight_z", config_.jerk_rate_weight_z);
    declareAndGet("max_speed_xy", config_.max_speed_xy);
    declareAndGet("max_acceleration_xy", config_.max_acceleration_xy);
    declareAndGet("max_jerk_xy", config_.max_jerk_xy);
    declareAndGet("max_jerk_rate_xy", config_.max_jerk_rate_xy);
    declareAndGet("max_speed_z", config_.max_speed_z);
    declareAndGet("max_acceleration_z", config_.max_acceleration_z);
    declareAndGet("max_measured_acceleration_z_m_s2", accel_gate_.max_abs_z_m_s2);
    declareAndGet("max_jerk_z", config_.max_jerk_z);
    declareAndGet("max_jerk_rate_z", config_.max_jerk_rate_z);
    declareAndGet("min_collective_specific_force_m_s2", config_.min_collective_specific_force_m_s2);
    declareAndGet("max_collective_specific_force_m_s2", config_.max_collective_specific_force_m_s2);
    declareAndGet("recovery_velocity_gain", recovery_velocity_gain_);
    declareAndGet("recovery_position_gain_z", recovery_position_gain_z_);
    declareAndGet("recovery_max_acceleration_xy", recovery_max_acceleration_xy_);
    declareAndGet("recovery_max_acceleration_z", recovery_max_acceleration_z_);
    declareAndGet("max_tilt", mapping_config_.max_tilt_rad);
    declareAndGet("enable_gazebo_rotor_feedback", enable_gazebo_rotor_feedback_);
    declareAndGet("rotor_joint_state_timeout_seconds", rotor_joint_state_timeout_seconds_);
    declareAndGet("rotor_state_skew_seconds", rotor_state_skew_seconds_);
    declareAndGet("disturbance_filter_tau_seconds", disturbance_filter_tau_seconds_);
    declareAndGet("max_disturbance_xy_m_s2", max_disturbance_xy_m_s2_);
    declareAndGet("max_disturbance_attitude_rate_rad_s", max_disturbance_attitude_rate_rad_s_);
    declareAndGet("vehicle_mass_kg", rotor_model_.vehicle_mass_kg);
    declareAndGet("rotor_thrust_coefficient", rotor_model_.rotor_thrust_coefficient);
    declareAndGet("rotor_velocity_slowdown", rotor_model_.rotor_velocity_slowdown);
    declareAndGet("rotor_max_speed_rad_s", rotor_model_.rotor_max_speed_rad_s);

    config_.gravity_m_s2 = mapping_config_.gravity_m_s2;
    config_.max_tilt_rad = mapping_config_.max_tilt_rad;

    // Fixed-size vector parameters use explicit defaults and shape checks.
    declare_parameter("q_xy", std::vector<double>{500.0, 100.0, 100.0});
    declare_parameter("s_xy", std::vector<double>{1000.0, 300.0, 300.0});
    declare_parameter("q_z", std::vector<double>{100.0, 30.0, 10.0});
    declare_parameter("s_z", std::vector<double>{100.0, 30.0, 10.0});
    const bool vector_parameters_valid =
      getArrayParameter("q_xy", config_.q_xy) && getArrayParameter("s_xy", config_.s_xy) &&
      getArrayParameter("q_z", config_.q_z) && getArrayParameter("s_z", config_.s_z);
    const bool update_rate_valid = std::isfinite(update_rate_hz_) && update_rate_hz_ > 0.0;
    config_valid_ =
      vector_parameters_valid && update_rate_valid && std::isfinite(reference_timeout_seconds_) &&
      reference_timeout_seconds_ > 0.0 && std::isfinite(state_timeout_seconds_) &&
      state_timeout_seconds_ > 0.0 && !output_frame_id_.empty() &&
      std::isfinite(ros_time_jump_tolerance_seconds_) && ros_time_jump_tolerance_seconds_ > 0.0 &&
      mpc_controller::translational::validConfig(config_) &&
      config_.solver_deadline_seconds < 1.0 / update_rate_hz_ && accel_gate_.valid() &&
      std::isfinite(recovery_velocity_gain_) && recovery_velocity_gain_ > 0.0 &&
      std::isfinite(recovery_position_gain_z_) && recovery_position_gain_z_ >= 0.0 &&
      std::isfinite(recovery_max_acceleration_xy_) && recovery_max_acceleration_xy_ > 0.0 &&
      std::isfinite(recovery_max_acceleration_z_) && recovery_max_acceleration_z_ > 0.0;
    config_valid_ = config_valid_ && rotor_joint_state_timeout_seconds_ > 0.0 &&
                    rotor_state_skew_seconds_ > 0.0 && disturbance_filter_tau_seconds_ > 0.0 &&
                    max_disturbance_xy_m_s2_ > 0.0 && max_disturbance_attitude_rate_rad_s_ > 0.0;

    mapping_config_valid_ = mpc_controller::force_attitude::validParameters(mapping_config_);

    // The controller consumes measured state and sampled reference streams,
    // then publishes solver diagnostics and a compact force/attitude setpoint.
    reference_subscription_ = create_subscription<Reference>(
      "reference_trajectory",
      10,
      [this](Reference::SharedPtr message) { referenceCallback(std::move(message)); }
    );
    state_subscription_ = create_subscription<State>(
      "vehicle_state", 10, [this](State::SharedPtr message) { stateCallback(std::move(message)); }
    );
    if (enable_gazebo_rotor_feedback_) {
      rotor_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
        "gazebo_rotor_joint_state",
        10,
        [this](sensor_msgs::msg::JointState::SharedPtr message) {
          rotorCallback(std::move(message));
        }
      );
    }
    output_publisher_ = create_publisher<Output>("mpc_translational_output", 10);
    setpoint_publisher_ = create_publisher<Setpoint>("force_attitude_setpoint", 10);

    if (!config_valid_) {
      RCLCPP_ERROR(get_logger(), "Invalid MPC configuration; controller updates disabled");
      return;
    }
    if (!mapping_config_valid_) {
      RCLCPP_ERROR(get_logger(), "Invalid force/attitude control configuration; output disabled");
    }

    controller_.emplace(
      config_,
      mpc_controller::application::RecoveryConfig{
        recovery_velocity_gain_,
        recovery_position_gain_z_,
        recovery_max_acceleration_xy_,
        recovery_max_acceleration_z_
      }
    );
    RCLCPP_INFO(get_logger(), "HPIPM coupled MPC initialized");
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / update_rate_hz_)
      ),
      std::bind(&MpcControllerNode::update, this)
    );
  }

private:
  template <typename T>
  void declareAndGet(const std::string &name, T &target) {
    declare_parameter(name, target);
    get_parameter(name, target);
  }

  using Reference = mpc_controller::msg::ReferenceTrajectory;
  using State = mpc_controller::msg::VehicleState;
  using Output = mpc_controller::msg::MpcTranslationalOutput;
  using Setpoint = mpc_controller::msg::ForceAttitudeSetpoint;
  using ValidatedReference = mpc_controller::translational::ValidatedTrajectory;
  using ReferencePoint = mpc_controller::translational::ReferencePoint;
  using MeasuredState = mpc_controller::translational::MeasuredState;
  using Horizon = mpc_controller::translational::ReferenceHorizon;
  using Sampler = mpc_controller::translational::ReferenceSampler;
  using FailureReason = mpc_controller::translational::FailureReason;
  using SteadyClock = mpc_controller::input_timing::SteadyClock;

  // Called with mutex_ held, before timestamp admission or trajectory sampling.
  void checkRosTime(const rclcpp::Time &ros_now, SteadyClock::time_point steady_now) {
    const mpc_controller::input_timing::ClockSample sample{ros_now.nanoseconds(), steady_now};
    const bool discontinuity =
      last_clock_sample_ && mpc_controller::input_timing::rosTimeDiscontinuous(
                              *last_clock_sample_, sample, ros_time_jump_tolerance_seconds_
                            );
    last_clock_sample_ = sample;
    if (!discontinuity) {
      return;
    }
    state_.reset();
    reference_.reset();
    reference_history_.reset();
    state_stamp_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    reference_stamp_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    state_received_at_ = {};
    rotor_received_at_ = {};
    last_disturbance_state_received_at_ = {};
    filtered_disturbance_xy_.setZero();
    reference_received_at_ = {};
    reference_trajectory_id_ = 0;
    stale_input_active_ = false;
    if (controller_) {
      controller_->reset();
    }
    RCLCPP_WARN(
      get_logger(),
      "ROS time discontinuity: inputs and warm start reset; waiting for new state/reference"
    );
  }

  bool getArrayParameter(const std::string &name, std::array<double, 3> &output) {
    const auto values = get_parameter(name).as_double_array();
    if (values.size() != output.size()) {
      RCLCPP_ERROR(get_logger(), "Parameter '%s' must contain exactly 3 values", name.c_str());
      config_valid_ = false;
      return false;
    }
    std::copy(values.begin(), values.end(), output.begin());
    return true;
  }

  void referenceCallback(Reference::SharedPtr message) {
    if (!message) {
      return;
    }
    if (message->header.frame_id.empty()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "MPC reference rejected: frame_id is empty"
      );
      return;
    }
    ValidatedReference converted;
    if ((message->header.stamp.sec == 0 && message->header.stamp.nanosec == 0) ||
        !mpc_controller::ros_adapter::toValidatedReference(*message, converted)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "MPC reference rejected: ");
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    const auto ros_now = get_clock()->now();
    const auto received_at = SteadyClock::now();
    checkRosTime(ros_now, received_at);
    const rclcpp::Time stamp(message->header.stamp);
    if (reference_stamp_.nanoseconds() != 0 && stamp < reference_stamp_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "MPC reference rejected: timestamp moved backwards"
      );
      return;
    }
    if (reference_) {
      reference_history_.push(std::move(*reference_));
    }
    reference_ = std::move(converted);
    reference_stamp_ = stamp;
    reference_trajectory_id_ = message->trajectory_id;
    reference_received_at_ = received_at;
  }

  void stateCallback(State::SharedPtr message) {
    if (!message) {
      return;
    }
    const rclcpp::Time stamp(message->header.stamp);
    if (stamp.nanoseconds() == 0) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    const auto ros_now = get_clock()->now();
    const auto received_at = SteadyClock::now();
    checkRosTime(ros_now, received_at);
    if (state_stamp_.nanoseconds() != 0 && stamp < state_stamp_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "MPC measured state rejected: timestamp moved backwards"
      );
      return;
    }
    state_ = std::move(*message);
    state_stamp_ = stamp;
    state_received_at_ = received_at;
  }

  void rotorCallback(sensor_msgs::msg::JointState::SharedPtr message) {
    if (!message || message->name.size() != message->velocity.size() ||
        (message->header.stamp.sec == 0 && message->header.stamp.nanosec == 0)) {
      return;
    }
    constexpr std::array<const char *, 4> rotor_names{
      "rotor_0_joint", "rotor_1_joint", "rotor_2_joint", "rotor_3_joint"
    };
    std::array<double, 4> joint_speed{};
    std::array<bool, 4> found{};
    for (std::size_t index = 0; index < message->name.size(); ++index) {
      for (std::size_t rotor = 0; rotor < rotor_names.size(); ++rotor) {
        const auto &name = message->name[index];
        const std::string_view suffix(rotor_names[rotor]);
        if (name.size() >= suffix.size() &&
            name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0) {
          joint_speed[rotor] = message->velocity[index];
          found[rotor] = true;
        }
      }
    }
    if (!std::all_of(found.begin(), found.end(), [](bool value) { return value; }) ||
        !mpc_controller::estimation::collectiveSpecificForce(rotor_model_, joint_speed)) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    const rclcpp::Time stamp(message->header.stamp);
    if (rotor_stamp_.nanoseconds() != 0 && stamp <= rotor_stamp_) {
      if (stamp < rotor_stamp_) {
        filtered_disturbance_xy_.setZero();
        last_disturbance_state_received_at_ = {};
      }
      return;
    }
    rotor_joint_speed_rad_s_ = joint_speed;
    rotor_stamp_ = stamp;
    rotor_received_at_ = SteadyClock::now();
  }

  Eigen::Vector2d filteredDisturbance(SteadyClock::time_point now) {
    const double rotor_age = mpc_controller::input_timing::ageSeconds(now, rotor_received_at_);
    const double sample_skew =
      std::abs(std::chrono::duration<double>(state_received_at_ - rotor_received_at_).count());
    if (!enable_gazebo_rotor_feedback_ || !std::isfinite(rotor_age) ||
        rotor_age > rotor_joint_state_timeout_seconds_ || sample_skew > rotor_state_skew_seconds_) {
      filtered_disturbance_xy_.setZero();
      last_disturbance_state_received_at_ = {};
      return Eigen::Vector2d::Zero();
    }
    if (state_received_at_ == last_disturbance_state_received_at_) {
      return filtered_disturbance_xy_;
    }
    const auto collective =
      mpc_controller::estimation::collectiveSpecificForce(rotor_model_, rotor_joint_speed_rad_s_);
    const Eigen::Quaterniond attitude(
      state_->attitude[0], state_->attitude[1], state_->attitude[2], state_->attitude[3]
    );
    const auto raw =
      collective
        ? mpc_controller::estimation::horizontalDisturbance(
            *collective, attitude, Eigen::Vector2d(state_->acceleration[0], state_->acceleration[1])
          )
        : std::nullopt;
    const double dt =
      last_disturbance_state_received_at_ == SteadyClock::time_point{}
        ? 0.0
        : std::chrono::duration<double>(state_received_at_ - last_disturbance_state_received_at_)
            .count();
    const bool attitude_moving =
      dt > 0.0 && attitude.angularDistance(last_disturbance_attitude_) / dt >
                    max_disturbance_attitude_rate_rad_s_;
    last_disturbance_state_received_at_ = state_received_at_;
    last_disturbance_attitude_ = attitude;
    if (!raw || raw->norm() > max_disturbance_xy_m_s2_ || attitude_moving) {
      return filtered_disturbance_xy_;
    }
    const double alpha = dt > 0.0 && dt < state_timeout_seconds_
                           ? 1.0 - std::exp(-dt / disturbance_filter_tau_seconds_)
                           : 1.0;
    filtered_disturbance_xy_ += alpha * (*raw - filtered_disturbance_xy_);
    RCLCPP_INFO_THROTTLE(
      get_logger(),
      *get_clock(),
      2000,
      "Gazebo rotor thrust: collective=%.2f m/s^2 disturbance_xy=[%.2f %.2f] m/s^2",
      *collective,
      filtered_disturbance_xy_.x(),
      filtered_disturbance_xy_.y()
    );
    return filtered_disturbance_xy_;
  }

  void update() {
    // One callback performs admission, horizon sampling, the selected MPC
    // backend, bounded recovery on failure, and force/attitude conversion.
    const auto callback_start = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(mutex_);
    const auto mutex_acquired = std::chrono::steady_clock::now();
    const double mutex_wait_seconds =
      std::chrono::duration<double>(mutex_acquired - callback_start).count();
    const double callback_period_seconds =
      callback_timing_initialized_
        ? std::chrono::duration<double>(callback_start - last_callback_start_).count()
        : 0.0;
    last_callback_start_ = callback_start;
    callback_timing_initialized_ = true;
    const auto now = get_clock()->now();
    const auto steady_now = SteadyClock::now();
    checkRosTime(now, steady_now);
    if (!config_valid_ || !controller_ || !state_) {
      return;
    }
    if (!reference_) {
      return;
    }
    const double reference_age =
      mpc_controller::input_timing::ageSeconds(steady_now, reference_received_at_);
    const double state_age =
      mpc_controller::input_timing::ageSeconds(steady_now, state_received_at_);
    const bool stale_input = !std::isfinite(reference_age) || reference_age < 0.0 ||
                             reference_age > reference_timeout_seconds_ ||
                             !std::isfinite(state_age) || state_age < 0.0 ||
                             state_age > state_timeout_seconds_;
    if (stale_input) {
      if (!stale_input_active_) {
        // A stale interval breaks the continuity assumed by the warm start and by the first-input
        // rate constraint.
        controller_->reset();
        stale_input_active_ = true;
      }
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        2000,
        "MPC update rejected: stale input: reference_age=%.3f s (limit %.3f s), state_age=%.3f s "
        "(limit %.3f s)",
        reference_age,
        reference_timeout_seconds_,
        state_age,
        state_timeout_seconds_
      );
      return;
    }
    if (stale_input_active_) {
      RCLCPP_INFO(
        get_logger(),
        "Input-rate memory were reset: reference_age=%.3f s, state_age=%.3f s",
        reference_age,
        state_age
      );
      stale_input_active_ = false;
    }
    if (strict_validation_ &&
        (!state_->valid || !state_->position_valid || !state_->velocity_valid ||
         !state_->acceleration_valid || state_->header.frame_id.empty())) {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        2000,
        "MPC update rejected: measured translational state is invalid"
      );
      return;
    }
    MeasuredState measured;
    measured.position = state_->position;
    measured.velocity = state_->velocity;
    const std::array<double, 3> raw_acceleration = state_->acceleration;
    measured.acceleration = raw_acceleration;
    if (!mpc_controller::translational::finite(measured.position) ||
        !mpc_controller::translational::finite(measured.velocity) ||
        !mpc_controller::translational::finite(measured.acceleration)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "MPC update rejected: non-finite values"
      );
      return;
    }
    if (strict_validation_) {
      if (!accel_gate_.accept(raw_acceleration)) {
        RCLCPP_WARN_THROTTLE(
          get_logger(),
          *get_clock(),
          2000,
          "MPC update rejected: acceleration is non-finite or |az|=%.3f exceeds %.3f m/s^2",
          std::abs(raw_acceleration[2]),
          accel_gate_.max_abs_z_m_s2
        );
        return;
      }
    }
    const Eigen::Vector2d disturbance_xy = filteredDisturbance(steady_now);
    measured.disturbance_enu_m_s2 = {disturbance_xy.x(), disturbance_xy.y(), 0.0};
    const double elapsed = now.seconds() - reference_->get().header_time_seconds;
    Horizon horizon;
    if (!Sampler::buildHorizon(*reference_, elapsed, config_.dt_first, config_.dt_later, horizon)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        2000,
        "MPC update rejected: reference cannot be sampled on the solver grid"
      );
      return;
    }
    const ReferencePoint command_reference = horizon.points.front();
    const auto runtime = controller_->update(measured, horizon, command_reference);
    const auto &result = runtime.result;
    std_msgs::msg::Header output_header;
    output_header.stamp = now;
    output_header.frame_id = output_frame_id_;
    Output output = mpc_controller::ros_adapter::toMpcOutputMessage(
      {output_header,
       reference_trajectory_id_,
       ++sequence_,
       measured,
       horizon.current,
       command_reference,
       state_->position_timestamp_sample_us,
       static_cast<std::uint64_t>(rclcpp::Time(state_->header.stamp).nanoseconds()),
       runtime}
    );
    constexpr std::uint64_t kSynchronizedEpochThresholdUs = 1000000000000ULL;
    const std::uint64_t position_sample_us = state_->position_timestamp_sample_us;
    if (position_sample_us >= kSynchronizedEpochThresholdUs) {
      const double sample_seconds = static_cast<double>(position_sample_us) * 1.0e-6;
      const double sample_age = now.seconds() - sample_seconds;
      ReferencePoint sample_reference;
      if (std::isfinite(sample_age) && sample_age >= 0.0 && sample_age <= state_timeout_seconds_ &&
          (mpc_controller::reference::ReferenceHistory::sampleCovered(
             *reference_, sample_seconds, sample_reference
           ) ||
           reference_history_.sample(sample_seconds, sample_reference))) {
        output.tracking_reference_valid = true;
        output.tracking_reference_timestamp_seconds = sample_seconds;
        output.tracking_reference_origin_timestamp_seconds =
          sample_seconds - sample_reference.time_from_start;
        output.tracking_reference_position = sample_reference.position;
        output.tracking_reference_velocity = sample_reference.velocity;
        output.tracking_reference_acceleration = sample_reference.acceleration;
      }
    }
    ++solve_count_;
    solve_time_total_seconds_ += result.solve_time_seconds;
    solve_time_max_seconds_ = std::max(solve_time_max_seconds_, result.solve_time_seconds);
    if (!result.valid) {
      recordCallbackTiming(output, callback_start, callback_period_seconds, mutex_wait_seconds);
      output_publisher_->publish(output);
      publishSetpoint(output.header, output.sequence, runtime.command, state_->yaw, 0.0, true);
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        2000,
        "MPC failed: %s coupled_status=%u iter=%d primal=%.3g dual=%.3g solve=%.3f ms; recovery "
        "a=[%.2f %.2f %.2f]",
        failureReasonString(result.failure_reason),
        static_cast<unsigned>(result.coupled.status),
        result.coupled.iterations,
        result.coupled.primal_residual,
        result.coupled.dual_residual,
        result.solve_time_seconds * 1000.0,
        runtime.command[0],
        runtime.command[1],
        runtime.command[2]
      );
      return;
    }

    recordCallbackTiming(output, callback_start, callback_period_seconds, mutex_wait_seconds);
    output_publisher_->publish(output);
    RCLCPP_INFO_THROTTLE(
      get_logger(),
      *get_clock(),
      2000,
      "MPC update seq=%lu measured_x0=[p %.3f %.3f %.3f v %.3f %.3f %.3f "
      "a_measured %.3f %.3f %.3f] "
      "u=[%.3f %.3f %.3f] ref_age=%.1f ms state_age=%.1f ms "
      "solve=%.3f ms mean=%.3f ms max=%.3f ms coupled_valid=%s "
      "tilt_max=%.3f thrust_max=%.3f",
      static_cast<unsigned long>(output.sequence),
      measured.position[0],
      measured.position[1],
      measured.position[2],
      measured.velocity[0],
      measured.velocity[1],
      measured.velocity[2],
      measured.acceleration[0],
      measured.acceleration[1],
      measured.acceleration[2],
      runtime.command[0],
      runtime.command[1],
      runtime.command[2],
      reference_age * 1.0e3,
      state_age * 1.0e3,
      output.solve_time_seconds * 1000.0,
      (solve_time_total_seconds_ / static_cast<double>(solve_count_)) * 1000.0,
      solve_time_max_seconds_ * 1000.0,
      result.coupled.valid ? "true" : "false",
      result.coupled.max_predicted_tilt_rad,
      result.coupled.max_predicted_collective_specific_force_m_s2
    );
    publishSetpoint(
      output.header,
      output.sequence,
      runtime.command,
      command_reference.yaw,
      command_reference.yaw_rate,
      false
    );
  }

  void recordCallbackTiming(
    Output &output,
    std::chrono::steady_clock::time_point callback_start,
    double callback_period_seconds,
    double mutex_wait_seconds
  ) const noexcept {
    output.callback_period_seconds = callback_period_seconds;
    output.callback_period_jitter_seconds =
      callback_period_seconds > 0.0 ? callback_period_seconds - 1.0 / update_rate_hz_ : 0.0;
    output.callback_execution_seconds =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - callback_start).count();
    output.mutex_wait_seconds = mutex_wait_seconds;
  }

  void publishSetpoint(
    const std_msgs::msg::Header &header,
    uint64_t sequence,
    const std::array<double, 3> &acceleration,
    double yaw,
    double yaw_rate,
    bool recovery
  ) {
    // Compensate vertical thrust with measured tilt, then map XY demand and
    // yaw into Euler attitude for the PX4 adapter.
    if (!mapping_config_valid_ || !state_)
      return;
    mpc_controller::force_attitude::Input mapping_input;
    mapping_input.desired_acceleration_m_s2 =
      Eigen::Vector3d(acceleration[0], acceleration[1], acceleration[2]);
    mapping_input.measured_body_to_world = Eigen::Quaterniond(
      state_->attitude[0], state_->attitude[1], state_->attitude[2], state_->attitude[3]
    );
    mapping_input.desired_yaw_rad = std::isfinite(yaw) ? yaw : state_->yaw;
    mapping_input.valid = strict_validation_ ? state_->attitude_valid : true;
    const auto mapping = mpc_controller::force_attitude::compute(mapping_config_, mapping_input);
    if (!mapping.valid) {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        2000,
        "Force/attitude output rejected: %s",
        mpc_controller::force_attitude::failureReasonName(mapping.failure_reason)
      );
      return;
    }
    if (mapping.desired_collective_specific_force_m_s2 <
          config_.min_collective_specific_force_m_s2 ||
        mapping.desired_collective_specific_force_m_s2 >
          config_.max_collective_specific_force_m_s2) {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        2000,
        "Force/attitude output rejected: collective=%.2f outside [%.2f, %.2f] m/s^2",
        mapping.desired_collective_specific_force_m_s2,
        config_.min_collective_specific_force_m_s2,
        config_.max_collective_specific_force_m_s2
      );
      return;
    }

    Setpoint setpoint;
    setpoint.header = header;
    setpoint.sequence = sequence;
    for (int i = 0; i < 3; ++i) {
      setpoint.desired_acceleration_m_s2[i] = mapping.desired_acceleration_m_s2[i];
      setpoint.desired_specific_force_world_m_s2[i] = mapping.desired_specific_force_world_m_s2[i];
    }
    setpoint.desired_attitude_wxyz = {
      mapping.desired_body_to_world.w(),
      mapping.desired_body_to_world.x(),
      mapping.desired_body_to_world.y(),
      mapping.desired_body_to_world.z()
    };
    // A malformed reference never reaches PX4. Recovery deliberately has a
    // zero yaw-rate feed-forward, so it holds the measured/current heading.
    if (!std::isfinite(yaw_rate)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "Force/attitude output rejected: non-finite yaw rate"
      );
      return;
    }
    setpoint.desired_yaw_rate_rad_s = yaw_rate;
    setpoint.desired_collective_specific_force_m_s2 =
      mapping.desired_collective_specific_force_m_s2;
    setpoint.tilt_angle_rad = mapping.tilt_angle_rad;
    setpoint.recovery_active = recovery;
    setpoint_publisher_->publish(setpoint);
    RCLCPP_INFO_THROTTLE(
      get_logger(),
      *get_clock(),
      2000,
      "Force/attitude setpoint seq=%lu a_des=[%.3f %.3f %.3f] "
      "specific_force=[%.3f %.3f %.3f] "
      "collective=%.3f m/s^2 tilt=%.3f rad mode=%s",
      static_cast<unsigned long>(setpoint.sequence),
      setpoint.desired_acceleration_m_s2[0],
      setpoint.desired_acceleration_m_s2[1],
      setpoint.desired_acceleration_m_s2[2],
      setpoint.desired_specific_force_world_m_s2[0],
      setpoint.desired_specific_force_world_m_s2[1],
      setpoint.desired_specific_force_world_m_s2[2],
      setpoint.desired_collective_specific_force_m_s2,
      setpoint.tilt_angle_rad,
      recovery ? "recovery" : "tracking"
    );
  }

  static const char *failureReasonString(FailureReason reason) noexcept {
    switch (reason) {
      case FailureReason::invalid_configuration:
        return "invalid configuration";
      case FailureReason::invalid_measured_state:
        return "invalid measured state";
      case FailureReason::invalid_reference:
        return "invalid reference";
      case FailureReason::solver_not_converged:
        return "solver not converged";
      case FailureReason::non_finite_solver_output:
        return "non-finite solver output";
      case FailureReason::none:
        return "none";
    }
    return "unknown";
  }

  std::mutex mutex_;
  bool config_valid_ = true;
  bool mapping_config_valid_ = true;
  bool stale_input_active_ = false;
  bool strict_validation_ = true;
  bool enable_gazebo_rotor_feedback_ = false;
  double update_rate_hz_ = 100.0;
  double reference_timeout_seconds_ = 1.5;
  double state_timeout_seconds_ = 0.25;
  double ros_time_jump_tolerance_seconds_ = 0.1;
  double recovery_velocity_gain_ = 1.0;
  double recovery_position_gain_z_ = 0.5;
  double recovery_max_acceleration_xy_ = 2.5;
  double recovery_max_acceleration_z_ = 1.5;
  double rotor_joint_state_timeout_seconds_ = 0.10;
  double rotor_state_skew_seconds_ = 0.05;
  double disturbance_filter_tau_seconds_ = 0.5;
  double max_disturbance_xy_m_s2_ = 3.0;
  double max_disturbance_attitude_rate_rad_s_ = 0.5;
  std::string output_frame_id_ = "map";
  mpc_controller::translational::Config config_{};
  mpc_controller::state_admission::AccelerationGate accel_gate_{};
  mpc_controller::force_attitude::Parameters mapping_config_{};
  mpc_controller::estimation::GazeboRotorModel rotor_model_{};
  std::array<double, 4> rotor_joint_speed_rad_s_{};
  Eigen::Vector2d filtered_disturbance_xy_ = Eigen::Vector2d::Zero();
  Eigen::Quaterniond last_disturbance_attitude_ = Eigen::Quaterniond::Identity();
  std::optional<mpc_controller::application::ControlRuntime> controller_;
  std::optional<ValidatedReference> reference_;
  mpc_controller::reference::ReferenceHistory reference_history_;
  std::optional<State> state_;
  rclcpp::Time reference_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time state_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time rotor_stamp_{0, 0, RCL_ROS_TIME};
  SteadyClock::time_point reference_received_at_{};
  SteadyClock::time_point state_received_at_{};
  SteadyClock::time_point rotor_received_at_{};
  SteadyClock::time_point last_disturbance_state_received_at_{};
  std::optional<mpc_controller::input_timing::ClockSample> last_clock_sample_;
  uint64_t reference_trajectory_id_ = 0;
  uint64_t sequence_ = 0;
  uint64_t solve_count_ = 0;
  double solve_time_total_seconds_ = 0.0;
  double solve_time_max_seconds_ = 0.0;
  std::chrono::steady_clock::time_point last_callback_start_{};
  bool callback_timing_initialized_ = false;
  rclcpp::Subscription<Reference>::SharedPtr reference_subscription_;
  rclcpp::Subscription<State>::SharedPtr state_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr rotor_subscription_;
  rclcpp::Publisher<Output>::SharedPtr output_publisher_;
  rclcpp::Publisher<Setpoint>::SharedPtr setpoint_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MpcControllerNode>());
  rclcpp::shutdown();
  return 0;
}
