#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>

#include <gtest/gtest.h>

#include "mpc/hpipm_solver.hpp"

namespace {

using mpc_controller::coupled_mpc::Clock;
using mpc_controller::coupled_mpc::Configuration;
using mpc_controller::coupled_mpc::Input;
using mpc_controller::coupled_mpc::Limits;
using mpc_controller::coupled_mpc::Reference;
using mpc_controller::coupled_mpc::Result;
using mpc_controller::coupled_mpc::Solver;
using mpc_controller::coupled_mpc::State;

Configuration configuration() {
  Configuration config;
  config.dt_first = 0.20;
  config.dt_later = 0.20;
  config.stage_weights_xy = {80.0, 550.0, 2.0};
  config.terminal_weights_xy = {100.0, 600.0, 4.0};
  config.stage_weights_z = {200.0, 350.0, 2.0};
  config.terminal_weights_z = {300.0, 400.0, 4.0};
  config.control_weights = {1.5, 1.5, 4.0};
  config.control_rate_weights = {1.0, 1.0, 1.0};
  config.max_speed_xy = 18.0;
  config.max_speed_z = 3.0;
  config.max_acceleration_xy = 6.0;
  config.max_acceleration_z = 5.0;
  config.max_control_xy = 6.0;
  config.max_control_z = 3.0;
  config.max_control_rate_xy = 8.0;
  config.max_control_rate_z = 4.0;
  config.gravity_m_s2 = 9.80665;
  config.max_tilt_rad = 0.6108652381980153;
  config.min_collective_specific_force_m_s2 = 1.0;
  config.max_collective_specific_force_m_s2 = 16.0;
  config.max_iterations = 400;
  config.absolute_tolerance = 0.0003;
  config.relative_tolerance = 0.001;
  return config;
}

Reference positionReference() {
  Reference reference{};
  for (State &state : reference) {
    state = State::Zero();
    state(0) = 100.0;
  }
  return reference;
}

Reference holdReference() {
  Reference reference{};
  for (State &state : reference) {
    state = State::Zero();
  }
  return reference;
}

double xySupport(const Input &input) {
  double support = 0.0;
  for (std::size_t side = 0; side < 3U; ++side) {
    const double angle = 2.0 * M_PI * static_cast<double>(side) / 6.0;
    support =
      std::max(support, std::abs(std::cos(angle) * input.x() + std::sin(angle) * input.y()));
  }
  return support;
}

double maximumPredictedXyAcceleration(const Result &result) {
  double maximum = 0.0;
  for (const State &state : result.prediction) {
    maximum = std::max(maximum, xySupport(state.segment<3>(6)));
  }
  return maximum;
}

Result solve(
  Solver &solver,
  const Reference &reference,
  const Input &last_control,
  double max_acceleration_xy,
  double max_acceleration_z,
  double max_jerk_xy = 8.0,
  double max_jerk_z = 4.0
) {
  const Limits limits{18.0, 3.0, max_acceleration_xy, max_acceleration_z, max_jerk_xy, max_jerk_z};
  return solver.solve(
    State::Zero(), reference, last_control, limits, Clock::now() + std::chrono::seconds(1)
  );
}

TEST(AccelerationInputEnvelope, MissionAccelerationTightensExistingCommandRows) {
  const Configuration config = configuration();
  Configuration fast_config = config;
  fast_config.max_control_rate_xy = 100.0;
  fast_config.max_control_rate_z = 100.0;
  Solver baseline(fast_config);
  Solver tightened(fast_config);
  ASSERT_TRUE(baseline.configured());
  ASSERT_TRUE(tightened.configured());

  const Reference reference = positionReference();
  const Input last_control = Input::Zero();
  const auto baseline_result = solve(baseline, reference, last_control, 6.0, 5.0, 100.0, 100.0);
  const auto tightened_result = solve(tightened, reference, last_control, 2.0, 1.0, 100.0, 100.0);

  ASSERT_TRUE(baseline_result.valid);
  ASSERT_TRUE(tightened_result.valid);
  EXPECT_TRUE(std::isfinite(baseline_result.primal_residual));
  EXPECT_TRUE(std::isfinite(baseline_result.dual_residual));
  EXPECT_GT(maximumPredictedXyAcceleration(baseline_result), 2.0);
  for (const State &state : tightened_result.prediction) {
    EXPECT_LE(xySupport(state.segment<3>(6)), 2.0 * std::cos(M_PI / 6.0) + 1.0e-3);
    EXPECT_LE(std::abs(state(8)), 1.0 + 1.0e-3);
  }
}

TEST(AccelerationInputEnvelope, ResetUsesAColdPrimalInitialization) {
  const Configuration config = configuration();
  Solver reused(config);
  Solver fresh(config);
  ASSERT_TRUE(reused.configured());
  ASSERT_TRUE(fresh.configured());

  const Reference reference = positionReference();
  const Input last_control = Input::Zero();
  ASSERT_TRUE(solve(reused, reference, last_control, 6.0, 5.0).valid);
  reused.reset();

  const auto reset_result = solve(reused, reference, last_control, 6.0, 5.0);
  const auto fresh_result = solve(fresh, reference, last_control, 6.0, 5.0);
  ASSERT_TRUE(reset_result.valid);
  ASSERT_TRUE(fresh_result.valid);
  EXPECT_NEAR((reset_result.first_control - fresh_result.first_control).norm(), 0.0, 1.0e-8);
}

TEST(AccelerationInputEnvelope, TighteningDoesNotMakeOutsidePreviousCommandInfeasible) {
  Solver solver(configuration());
  ASSERT_TRUE(solver.configured());

  const double face_bound = 6.0 * std::cos(M_PI / 6.0);
  const std::array<Input, 2> previous_commands{
    Input(face_bound, 0.0, 3.0), Input(0.5 * face_bound, std::sqrt(3.0) * 0.5 * face_bound, -3.0)
  };
  for (std::size_t index = 0; index < previous_commands.size(); ++index) {
    const Input &previous_command = previous_commands[index];
    SCOPED_TRACE(index);
    solver.reset();
    const auto result = solve(solver, holdReference(), previous_command, 2.0, 1.0);

    ASSERT_TRUE(result.valid) << "status=" << static_cast<int>(result.status)
                              << " violation=" << result.max_constraint_violation
                              << " primal=" << result.primal_residual
                              << " dual=" << result.dual_residual;
    EXPECT_LE(
      xySupport(result.first_control - previous_command), 8.0 * 0.20 * std::cos(M_PI / 6.0) + 1.0e-3
    );
    EXPECT_LE(std::abs(result.first_control.z() - previous_command.z()), 4.0 * 0.20 + 1.0e-3);
    EXPECT_LE(xySupport(result.first_control), 6.0 * std::cos(M_PI / 6.0) + 1.0e-3);
    EXPECT_LE(std::abs(result.first_control.z()), 3.0 + 1.0e-3);

    for (const State &state : result.prediction) {
      EXPECT_LE(xySupport(state.segment<3>(6)), 2.0 * std::cos(M_PI / 6.0) + 1.0e-2);
      EXPECT_LE(std::abs(state(8)), 1.0 + 1.0e-2);
    }
  }
}

TEST(AccelerationInputEnvelope, RecoveryCommandAnchorsTheNextRateConstraint) {
  Solver solver(configuration());
  ASSERT_TRUE(solver.configured());

  const Input recovery_command(2.0, -1.0, 1.0);
  const auto result = solve(solver, holdReference(), recovery_command, 6.0, 5.0);

  ASSERT_TRUE(result.valid) << "status=" << static_cast<int>(result.status)
                            << " violation=" << result.max_constraint_violation;
  EXPECT_LE(
    xySupport(result.first_control - recovery_command), 8.0 * 0.20 * std::cos(M_PI / 6.0) + 1.0e-3
  );
  EXPECT_LE(std::abs(result.first_control.z() - recovery_command.z()), 4.0 * 0.20 + 1.0e-3);
}

TEST(VelocityEnvelope, AllowsEighteenMetersPerSecondAlongX) {
  const Configuration config = configuration();
  Solver solver(config);
  ASSERT_TRUE(solver.configured());

  State initial = State::Zero();
  initial(3) = config.max_speed_xy;
  Reference reference{};
  for (std::size_t step = 0; step < reference.size(); ++step) {
    State &state = reference[step];
    state = State::Zero();
    state(0) = config.max_speed_xy * (config.dt_first + step * config.dt_later);
    state(3) = config.max_speed_xy;
  }

  const Limits limits{18.0, 3.0, 6.0, 5.0, 6.0, 3.0};
  const auto result =
    solver.solve(initial, reference, Input::Zero(), limits, Clock::now() + std::chrono::seconds(1));

  ASSERT_TRUE(result.valid) << "status=" << static_cast<int>(result.status)
                            << " violation=" << result.max_constraint_violation;
  for (const State &state : result.prediction) {
    EXPECT_NEAR(state(3), 18.0, 1.0e-2);
    EXPECT_LE(state.segment<2>(3).norm(), 18.0 + 1.0e-2);
  }
}

TEST(VelocityEnvelope, BoundsDiagonalPredictedSpeed) {
  Solver solver(configuration());
  ASSERT_TRUE(solver.configured());

  Reference reference{};
  for (State &state : reference) {
    state = State::Zero();
    state(0) = 100.0;
    state(1) = 100.0;
    state(3) = 18.0;
    state(4) = 18.0;
  }

  const Limits limits{18.0, 3.0, 6.0, 5.0, 6.0, 3.0};
  const auto result = solver.solve(
    State::Zero(), reference, Input::Zero(), limits, Clock::now() + std::chrono::seconds(1)
  );

  ASSERT_TRUE(result.valid) << "status=" << static_cast<int>(result.status)
                            << " violation=" << result.max_constraint_violation;
  for (const State &state : result.prediction) {
    EXPECT_LE(state.segment<2>(3).norm(), 18.0 + 1.0e-2);
  }
}

}  // namespace
