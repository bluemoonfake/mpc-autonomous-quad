#include "safety/control_runtime.hpp"

#include <gtest/gtest.h>

TEST(ControlRuntime, UsesBoundedRecoveryWhenControllerInputIsInvalid) {
  mpc_controller::translational::Config config;
  mpc_controller::application::ControlRuntime runtime(
    config, mpc_controller::application::RecoveryConfig{1.0, 0.5, 2.0, 1.5}
  );

  mpc_controller::translational::MeasuredState measured;
  measured.velocity = {4.0, 3.0, 1.0};
  mpc_controller::translational::ReferencePoint reference;
  reference.position[2] = 4.0;
  mpc_controller::translational::ReferenceHorizon horizon;

  const auto output = runtime.update(measured, horizon, reference);

  EXPECT_FALSE(output.result.valid);
  EXPECT_TRUE(output.recovery_active);
  EXPECT_NEAR(output.command[0], -1.6, 1.0e-12);
  EXPECT_NEAR(output.command[1], -1.2, 1.0e-12);
  EXPECT_NEAR(output.command[2], 1.0, 1.0e-12);
}
