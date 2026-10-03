#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace mpc_controller::force_attitude {

using Vector3 = Eigen::Vector3d;

inline constexpr double kMinMeasuredTiltCosine = 0.5;

struct Parameters {
  double gravity_m_s2 = 9.80665;
  double max_tilt_rad = 1.5707963267948966;
};

struct Input {
  // Acceleration and yaw use ENU; the measured quaternion maps body FLU to ENU.
  Vector3 desired_acceleration_m_s2{};
  Eigen::Quaterniond measured_body_to_world{Eigen::Quaterniond::Identity()};
  double desired_yaw_rad = 0.0;
  bool valid = false;
};

enum class FailureReason {
  none,
  invalid_parameters,
  non_finite_input,
  invalid_input,
  degenerate_force,
  tilt_limit,
  degenerate_heading_basis,
  invalid_rotation,
  non_finite_output
};

inline const char *failureReasonName(FailureReason reason) noexcept {
  switch (reason) {
    case FailureReason::none:
      return "NONE";
    case FailureReason::invalid_parameters:
      return "INVALID_PARAMETERS";
    case FailureReason::non_finite_input:
      return "NON_FINITE_INPUT";
    case FailureReason::invalid_input:
      return "INVALID_INPUT";
    case FailureReason::degenerate_force:
      return "DEGENERATE_FORCE";
    case FailureReason::tilt_limit:
      return "TILT_LIMIT";
    case FailureReason::degenerate_heading_basis:
      return "DEGENERATE_HEADING_BASIS";
    case FailureReason::invalid_rotation:
      return "INVALID_ROTATION";
    case FailureReason::non_finite_output:
      return "NON_FINITE_OUTPUT";
  }
  return "UNKNOWN";
}

struct Output {
  bool valid = false;
  FailureReason failure_reason = FailureReason::none;
  Vector3 desired_acceleration_m_s2{};
  Vector3 desired_specific_force_world_m_s2{};
  Eigen::Quaterniond desired_body_to_world{Eigen::Quaterniond::Identity()};
  double desired_collective_specific_force_m_s2 = 0.0;
  double tilt_angle_rad = 0.0;
};

inline bool finite(const Vector3 &value) noexcept {
  return value.allFinite();
}

inline bool validParameters(const Parameters &parameters) noexcept {
  return std::isfinite(parameters.gravity_m_s2) && parameters.gravity_m_s2 > 0.0 &&
         std::isfinite(parameters.max_tilt_rad) && parameters.max_tilt_rad > 0.0 &&
         parameters.max_tilt_rad <= 0.5 * M_PI;
}

inline double compensatedCollectiveSpecificForce(
  const Parameters &parameters, const Input &input
) noexcept {
  // R(2,2)=cos(roll_measured)*cos(pitch_measured); mass cancels in T/m.
  const double measured_tilt_cosine =
    input.measured_body_to_world.normalized().toRotationMatrix()(2, 2);
  return (parameters.gravity_m_s2 + input.desired_acceleration_m_s2.z()) /
         std::max(measured_tilt_cosine, kMinMeasuredTiltCosine);
}

inline std::optional<Vector3> sanitizeDesiredSpecificForce(
  const Vector3 &force_world, double max_tilt_rad, double &tilt_angle_rad
) noexcept {
  if (!finite(force_world) || !std::isfinite(max_tilt_rad) || max_tilt_rad <= 0.0 ||
      max_tilt_rad > 0.5 * M_PI) {
    return std::nullopt;
  }
  const double norm = force_world.norm();
  if (!std::isfinite(norm) || norm < 1.0e-9 || force_world.z() <= 1.0e-9) {
    return std::nullopt;
  }
  // Check total commanded tilt, rather than limiting roll and pitch separately.
  const Vector3 normalized = force_world / norm;
  tilt_angle_rad = std::acos(std::clamp(normalized.z(), -1.0, 1.0));
  if (!std::isfinite(tilt_angle_rad) || tilt_angle_rad > max_tilt_rad + 1.0e-9) {
    return std::nullopt;
  }
  return normalized;
}

inline std::optional<Eigen::Quaterniond> eulerAttitude(
  const Vector3 &desired_acceleration, double collective_specific_force, double desired_yaw_rad
) noexcept {
  // A positive upward thrust component requires horizontal acceleration < T/m.
  if (!(desired_acceleration.head<2>().norm() < collective_specific_force)) {
    return std::nullopt;
  }
  const double sin_yaw = std::sin(desired_yaw_rad);
  const double cos_yaw = std::cos(desired_yaw_rad);
  const double sin_roll =
    (desired_acceleration.x() * sin_yaw - desired_acceleration.y() * cos_yaw) /
    collective_specific_force;
  const double roll = std::asin(std::clamp(sin_roll, -1.0, 1.0));
  const double sin_pitch =
    (desired_acceleration.x() * cos_yaw + desired_acceleration.y() * sin_yaw) /
    (collective_specific_force * std::cos(roll));
  const double pitch = std::asin(std::clamp(sin_pitch, -1.0, 1.0));
  return (Eigen::AngleAxisd(desired_yaw_rad, Vector3::UnitZ()) *
          Eigen::AngleAxisd(pitch, Vector3::UnitY()) * Eigen::AngleAxisd(roll, Vector3::UnitX()))
    .normalized();
}

inline Output compute(const Parameters &parameters, const Input &input) noexcept {
  Output output;
  output.desired_acceleration_m_s2 = input.desired_acceleration_m_s2;
  if (!validParameters(parameters)) {
    output.failure_reason = FailureReason::invalid_parameters;
    return output;
  }
  const double measured_attitude_norm = input.measured_body_to_world.norm();
  if (!finite(input.desired_acceleration_m_s2) || !std::isfinite(input.desired_yaw_rad) ||
      !input.measured_body_to_world.coeffs().allFinite() ||
      !std::isfinite(measured_attitude_norm)) {
    output.failure_reason = FailureReason::non_finite_input;
    return output;
  }
  if (!input.valid || measured_attitude_norm < 1.0e-9) {
    output.failure_reason = FailureReason::invalid_input;
    return output;
  }

  output.desired_collective_specific_force_m_s2 =
    compensatedCollectiveSpecificForce(parameters, input);
  if (!std::isfinite(output.desired_collective_specific_force_m_s2) ||
      output.desired_collective_specific_force_m_s2 <= 1.0e-9) {
    output.failure_reason = FailureReason::degenerate_force;
    return output;
  }
  const auto desired_attitude = eulerAttitude(
    input.desired_acceleration_m_s2,
    output.desired_collective_specific_force_m_s2,
    input.desired_yaw_rad
  );
  if (!desired_attitude) {
    output.failure_reason = FailureReason::tilt_limit;
    return output;
  }
  output.desired_body_to_world = *desired_attitude;
  if (!output.desired_body_to_world.coeffs().allFinite()) {
    output.failure_reason = FailureReason::invalid_rotation;
    return output;
  }
  // Report the force represented by the actual attitude/collective command.
  output.desired_specific_force_world_m_s2 = output.desired_collective_specific_force_m_s2 *
                                             output.desired_body_to_world.toRotationMatrix().col(2);
  if (!sanitizeDesiredSpecificForce(
        output.desired_specific_force_world_m_s2, parameters.max_tilt_rad, output.tilt_angle_rad
      )) {
    output.failure_reason = FailureReason::tilt_limit;
    return output;
  }

  output.valid = true;
  output.failure_reason = FailureReason::none;
  return output;
}

}  // namespace mpc_controller::force_attitude

namespace mpc_controller::px4_thrust {

inline constexpr double kRotorCount = 4.0;

// Rotor model: total thrust [N] = 4 * b * omega^2, with omega in rad/s.
struct Mapping {
  double vehicle_mass_kg = 1.535;
  double rotor_thrust_coefficient = 1.88e-4;  // N / (rad/s)^2
  double rotor_max_speed_rad_s = 189.0;
  double min_normalized_thrust = 0.25;
  double max_normalized_thrust = 0.95;
};

inline double maximumThrustN(const Mapping &mapping) noexcept {
  return kRotorCount * mapping.rotor_thrust_coefficient * mapping.rotor_max_speed_rad_s *
         mapping.rotor_max_speed_rad_s;
}

inline bool valid(const Mapping &mapping) noexcept {
  return std::isfinite(mapping.vehicle_mass_kg) && mapping.vehicle_mass_kg > 0.0 &&
         std::isfinite(mapping.rotor_thrust_coefficient) &&
         mapping.rotor_thrust_coefficient > 0.0 && std::isfinite(mapping.rotor_max_speed_rad_s) &&
         mapping.rotor_max_speed_rad_s > 0.0 && std::isfinite(maximumThrustN(mapping)) &&
         maximumThrustN(mapping) > 0.0 && std::isfinite(mapping.min_normalized_thrust) &&
         mapping.min_normalized_thrust >= 0.0 && std::isfinite(mapping.max_normalized_thrust) &&
         mapping.max_normalized_thrust > 0.0 && mapping.max_normalized_thrust <= 1.0 &&
         mapping.min_normalized_thrust <= mapping.max_normalized_thrust;
}

// Convert positive collective T/m [m/s^2] to clamped, negative body-FRD Z thrust.
inline std::optional<double> specificForceToBodyFrdZ(
  double specific_force_m_s2, const Mapping &mapping
) noexcept {
  if (!valid(mapping) || !std::isfinite(specific_force_m_s2) || specific_force_m_s2 < 0.0) {
    return std::nullopt;
  }
  const double thrust_n = mapping.vehicle_mass_kg * specific_force_m_s2;
  if (!std::isfinite(thrust_n)) {
    return std::nullopt;
  }
  return -std::clamp(
    thrust_n / maximumThrustN(mapping), mapping.min_normalized_thrust, mapping.max_normalized_thrust
  );
}

}  // namespace mpc_controller::px4_thrust

namespace mpc_controller::px4_control {

using Quaternion = Eigen::Quaterniond;
using Vector3 = Eigen::Vector3d;

inline bool finiteQuaternion(const Quaternion &q) noexcept {
  return std::isfinite(q.w()) && std::isfinite(q.x()) && std::isfinite(q.y()) &&
         std::isfinite(q.z());
}

inline std::optional<Quaternion> fluEnuToFrdNed(const Quaternion &q_flu_enu) noexcept {
  if (!finiteQuaternion(q_flu_enu)) {
    return std::nullopt;
  }
  const double norm = q_flu_enu.norm();
  if (!std::isfinite(norm) || norm < 1.0e-9) {
    return std::nullopt;
  }

  // Coordinate transforms: v_NED = C_NED_ENU v_ENU and v_FLU = C_FLU_FRD v_FRD.
  const Eigen::Matrix3d c_ned_enu =
    (Eigen::Matrix3d() << 0.0, 1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, -1.0).finished();
  const Eigen::Matrix3d c_flu_frd =
    (Eigen::Matrix3d() << 1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, -1.0).finished();
  const Eigen::Matrix3d r_ned_frd =
    c_ned_enu * q_flu_enu.normalized().toRotationMatrix() * c_flu_frd;
  if (!r_ned_frd.allFinite() || std::abs(r_ned_frd.determinant() - 1.0) > 1.0e-9) {
    return std::nullopt;
  }

  const Quaternion q_ned_frd(r_ned_frd);
  if (!finiteQuaternion(q_ned_frd) || q_ned_frd.norm() < 1.0e-9) {
    return std::nullopt;
  }
  return q_ned_frd.normalized();
}

inline std::optional<Quaternion> frdNedToFluEnu(const Quaternion &q_frd_ned) noexcept {
  return fluEnuToFrdNed(q_frd_ned);
}

inline std::optional<double> enuYawRateToNed(double yaw_rate_enu_rad_s) noexcept {
  if (!std::isfinite(yaw_rate_enu_rad_s)) {
    return std::nullopt;
  }
  // yaw_NED = pi/2 - yaw_ENU, hence yaw_rate_NED = -yaw_rate_ENU.
  return -yaw_rate_enu_rad_s;
}

inline std::optional<Quaternion> withEnuYaw(
  const Quaternion &desired_body_flu_to_world_enu, double yaw_enu_rad
) noexcept {
  if (!finiteQuaternion(desired_body_flu_to_world_enu) || !std::isfinite(yaw_enu_rad)) {
    return std::nullopt;
  }
  const double norm = desired_body_flu_to_world_enu.norm();
  if (!std::isfinite(norm) || norm < 1.0e-9) {
    return std::nullopt;
  }

  const Vector3 body_z = desired_body_flu_to_world_enu.normalized().toRotationMatrix().col(2);
  const Vector3 heading(std::cos(yaw_enu_rad), std::sin(yaw_enu_rad), 0.0);
  Vector3 body_y = body_z.cross(heading);
  if (!body_z.allFinite() || !body_y.allFinite() || body_y.norm() < 1.0e-9) {
    return std::nullopt;
  }
  body_y.normalize();
  Vector3 body_x = body_y.cross(body_z);
  if (!body_x.allFinite() || body_x.norm() < 1.0e-9) {
    return std::nullopt;
  }
  body_x.normalize();

  Eigen::Matrix3d rotation;
  rotation.col(0) = body_x;
  rotation.col(1) = body_y;
  rotation.col(2) = body_z.normalized();
  if (!rotation.allFinite() || std::abs(rotation.determinant() - 1.0) > 1.0e-9) {
    return std::nullopt;
  }
  return Quaternion(rotation).normalized();
}

}  // namespace mpc_controller::px4_control

namespace mpc_controller::frame {

using Vector3 = std::array<double, 3>;
using Quaternion = std::array<double, 4>;  // Hamilton order: w, x, y, z

struct Px4LocalPositionSample {
  uint64_t timestamp_sample = 0;
  bool xy_valid = false;
  bool z_valid = false;
  bool v_xy_valid = false;
  bool v_z_valid = false;
  bool heading_good_for_control = false;
  Vector3 position_ned{};
  Vector3 velocity_ned{};
  Vector3 acceleration_ned{};
};

struct Px4AttitudeSample {
  uint64_t timestamp_sample = 0;
  Quaternion body_frd_to_world_ned{1.0, 0.0, 0.0, 0.0};
};

struct Px4AngularVelocitySample {
  uint64_t timestamp_sample = 0;
  Vector3 body_rate_frd{};
};

struct VehicleStateData {
  Vector3 position_enu{};
  Vector3 velocity_enu{};
  Vector3 acceleration_enu{};
  Quaternion body_flu_to_world_enu{1.0, 0.0, 0.0, 0.0};
  double yaw_enu = 0.0;
  bool position_valid = false;
  bool velocity_valid = false;
  bool acceleration_valid = false;
  bool attitude_valid = false;
  bool body_rate_valid = false;
  bool heading_valid = false;
  bool control_ready = false;
};

inline bool timestampMonotonic(uint64_t previous, uint64_t current) noexcept {
  return current != 0 && (previous == 0 || current >= previous);
}

inline bool synchronizedTimestamp(uint64_t timestamp) noexcept {
  // Microseconds since Unix epoch are currently O(10^15); PX4 boot time is
  // O(10^8..10^11). Keep independent monotonic histories for both domains.
  constexpr uint64_t synchronized_epoch_threshold_us = 1000000000000ULL;
  return timestamp >= synchronized_epoch_threshold_us;
}

inline bool finite(const Vector3 &value) noexcept {
  return std::isfinite(value[0]) && std::isfinite(value[1]) && std::isfinite(value[2]);
}

inline bool finite(const Quaternion &value) noexcept {
  return std::isfinite(value[0]) && std::isfinite(value[1]) && std::isfinite(value[2]) &&
         std::isfinite(value[3]);
}

inline Vector3 nedToEnu(const Vector3 &value_ned) noexcept {
  return {value_ned[1], value_ned[0], -value_ned[2]};
}

inline std::array<std::array<double, 3>, 3> quaternionToMatrix(const Quaternion &q) noexcept {
  const double w = q[0];
  const double x = q[1];
  const double y = q[2];
  const double z = q[3];
  return {
    {{1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)},
     {2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)},
     {2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)}}
  };
}

inline Quaternion matrixToQuaternion(const std::array<std::array<double, 3>, 3> &r) noexcept {
  Quaternion q{};
  const double trace = r[0][0] + r[1][1] + r[2][2];
  if (trace > 0.0) {
    const double s = 0.5 / std::sqrt(trace + 1.0);
    q[0] = 0.25 / s;
    q[1] = (r[2][1] - r[1][2]) * s;
    q[2] = (r[0][2] - r[2][0]) * s;
    q[3] = (r[1][0] - r[0][1]) * s;
  } else if (r[0][0] > r[1][1] && r[0][0] > r[2][2]) {
    const double s = 2.0 * std::sqrt(std::max(1.0e-16, 1.0 + r[0][0] - r[1][1] - r[2][2]));
    q[0] = (r[2][1] - r[1][2]) / s;
    q[1] = 0.25 * s;
    q[2] = (r[0][1] + r[1][0]) / s;
    q[3] = (r[0][2] + r[2][0]) / s;
  } else if (r[1][1] > r[2][2]) {
    const double s = 2.0 * std::sqrt(std::max(1.0e-16, 1.0 + r[1][1] - r[0][0] - r[2][2]));
    q[0] = (r[0][2] - r[2][0]) / s;
    q[1] = (r[0][1] + r[1][0]) / s;
    q[2] = 0.25 * s;
    q[3] = (r[1][2] + r[2][1]) / s;
  } else {
    const double s = 2.0 * std::sqrt(std::max(1.0e-16, 1.0 + r[2][2] - r[0][0] - r[1][1]));
    q[0] = (r[1][0] - r[0][1]) / s;
    q[1] = (r[0][2] + r[2][0]) / s;
    q[2] = (r[1][2] + r[2][1]) / s;
    q[3] = 0.25 * s;
  }
  return q;
}

inline bool convert(
  const Px4LocalPositionSample &local_position,
  const Px4AttitudeSample &attitude,
  const Px4AngularVelocitySample &angular_velocity,
  VehicleStateData &output
) noexcept {
  output.position_valid =
    local_position.xy_valid && local_position.z_valid && finite(local_position.position_ned);
  output.velocity_valid =
    local_position.v_xy_valid && local_position.v_z_valid && finite(local_position.velocity_ned);
  output.acceleration_valid = finite(local_position.acceleration_ned);
  output.attitude_valid = finite(attitude.body_frd_to_world_ned);
  output.body_rate_valid = finite(angular_velocity.body_rate_frd);
  output.heading_valid = local_position.heading_good_for_control;
  output.control_ready = false;

  if (local_position.timestamp_sample == 0 || attitude.timestamp_sample == 0 ||
      angular_velocity.timestamp_sample == 0 || !output.position_valid || !output.velocity_valid ||
      !output.acceleration_valid || !output.attitude_valid || !output.body_rate_valid) {
    return false;
  }

  const auto &q_px4 = attitude.body_frd_to_world_ned;
  const double q_norm = std::sqrt(
    q_px4[0] * q_px4[0] + q_px4[1] * q_px4[1] + q_px4[2] * q_px4[2] + q_px4[3] * q_px4[3]
  );
  if (!std::isfinite(q_norm) || q_norm < 1.0e-9) {
    output.attitude_valid = false;
    return false;
  }

  Quaternion q_normalized{
    q_px4[0] / q_norm, q_px4[1] / q_norm, q_px4[2] / q_norm, q_px4[3] / q_norm
  };
  const auto r_ned_frd = quaternionToMatrix(q_normalized);

  // C_ENU_NED * R_NED_FRD * C_FRD_FLU.
  const std::array<int, 3> world_axis{1, 0, 2};
  const std::array<double, 3> world_sign{1.0, 1.0, -1.0};
  const std::array<double, 3> body_sign{1.0, -1.0, -1.0};
  std::array<std::array<double, 3>, 3> r_enu_flu{};
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      r_enu_flu[row][col] = world_sign[row] * r_ned_frd[world_axis[row]][col] * body_sign[col];
    }
  }

  output.position_enu = nedToEnu(local_position.position_ned);
  output.velocity_enu = nedToEnu(local_position.velocity_ned);
  output.acceleration_enu = nedToEnu(local_position.acceleration_ned);
  output.body_flu_to_world_enu = matrixToQuaternion(r_enu_flu);
  output.yaw_enu = std::atan2(r_enu_flu[1][0], r_enu_flu[0][0]);
  const bool finite_output = std::isfinite(output.yaw_enu) && finite(output.position_enu) &&
                             finite(output.velocity_enu) && finite(output.acceleration_enu) &&
                             finite(output.body_flu_to_world_enu);
  if (!finite_output) {
    output.position_valid = false;
    output.velocity_valid = false;
    output.acceleration_valid = false;
    output.attitude_valid = false;
    output.body_rate_valid = false;
    return false;
  }

  output.control_ready = output.position_valid && output.velocity_valid &&
                         output.acceleration_valid && output.attitude_valid &&
                         output.body_rate_valid && output.heading_valid;
  return true;
}

}  // namespace mpc_controller::frame
