#include "estimation/gazebo_rotor_disturbance.hpp"

#include <array>
#include <cmath>

#include <gtest/gtest.h>

namespace {

using mpc_controller::estimation::collectiveSpecificForce;
using mpc_controller::estimation::GazeboRotorModel;
using mpc_controller::estimation::horizontalDisturbance;

TEST(GazeboRotorDisturbance, JointSpeedUsesSimulationSlowdown) {
  const GazeboRotorModel model;
  const std::array<double, 4> joint_speed{25.0, -25.0, 25.0, -25.0};
  const auto collective = collectiveSpecificForce(model, joint_speed);
  ASSERT_TRUE(collective);
  EXPECT_NEAR(
    *collective,
    4.0 * model.rotor_thrust_coefficient * 500.0 * 500.0 / model.vehicle_mass_kg,
    1.0e-9
  );
  EXPECT_FALSE(collectiveSpecificForce(model, {0.0, 0.0, 0.0, 60.0}));
}

TEST(GazeboRotorDisturbance, SeparatesHorizontalThrustFromMotion) {
  const Eigen::Quaterniond attitude(Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitY()));
  const double collective = 10.0;
  const Eigen::Vector2d motion_acceleration(10.0 * std::sin(0.3) - 1.5, 0.0);
  const auto disturbance = horizontalDisturbance(collective, attitude, motion_acceleration);
  ASSERT_TRUE(disturbance);
  EXPECT_NEAR(disturbance->x(), -1.5, 1.0e-10);
  EXPECT_NEAR(disturbance->y(), 0.0, 1.0e-10);
}

}  // namespace
