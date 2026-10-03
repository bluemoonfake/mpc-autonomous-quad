#pragma once

#include <array>
#include <cmath>
#include <optional>

#include <Eigen/Geometry>

namespace mpc_controller::estimation {

struct GazeboRotorModel {
  double vehicle_mass_kg = 2.0643076923076924;
  double rotor_thrust_coefficient = 8.54858e-6;  // N / (rad/s)^2
  double rotor_velocity_slowdown = 20.0;
  double rotor_max_speed_rad_s = 1000.0;
};

// Gazebo joint speed is slowed for simulation. The motor model computes
// physical thrust from joint speed multiplied by rotor_velocity_slowdown.
inline std::optional<double> collectiveSpecificForce(
  const GazeboRotorModel &model, const std::array<double, 4> &joint_speed_rad_s
) noexcept {
  if (!(std::isfinite(model.vehicle_mass_kg) && model.vehicle_mass_kg > 0.0 &&
        std::isfinite(model.rotor_thrust_coefficient) && model.rotor_thrust_coefficient > 0.0 &&
        std::isfinite(model.rotor_velocity_slowdown) && model.rotor_velocity_slowdown > 0.0 &&
        std::isfinite(model.rotor_max_speed_rad_s) && model.rotor_max_speed_rad_s > 0.0)) {
    return std::nullopt;
  }
  double thrust_newtons = 0.0;
  for (double joint_speed : joint_speed_rad_s) {
    const double motor_speed = std::abs(joint_speed) * model.rotor_velocity_slowdown;
    if (!std::isfinite(motor_speed) || motor_speed > model.rotor_max_speed_rad_s * 1.05) {
      return std::nullopt;
    }
    thrust_newtons += model.rotor_thrust_coefficient * motor_speed * motor_speed;
  }
  return thrust_newtons / model.vehicle_mass_kg;
}

// Returns measured XY motion acceleration minus the actual thrust acceleration
// in world ENU. Only XY is estimated; gravity has no horizontal component.
inline std::optional<Eigen::Vector2d> horizontalDisturbance(
  double collective_specific_force_m_s2,
  const Eigen::Quaterniond &body_flu_to_world_enu,
  const Eigen::Vector2d &measured_acceleration_enu_m_s2
) noexcept {
  const double norm = body_flu_to_world_enu.norm();
  if (!std::isfinite(collective_specific_force_m_s2) || collective_specific_force_m_s2 < 0.0 ||
      !std::isfinite(norm) || norm < 1.0e-9 || !body_flu_to_world_enu.coeffs().allFinite() ||
      !measured_acceleration_enu_m_s2.allFinite()) {
    return std::nullopt;
  }
  const Eigen::Vector3d thrust_axis = body_flu_to_world_enu.normalized().toRotationMatrix().col(2);
  return measured_acceleration_enu_m_s2 - collective_specific_force_m_s2 * thrust_axis.head<2>();
}

}  // namespace mpc_controller::estimation
