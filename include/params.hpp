#pragma once

#include <array>

namespace uav_mpc {

inline constexpr double kDefaultDtFirstSeconds = 0.20;
inline constexpr double kDefaultDtLaterSeconds = 0.20;

struct MpcParameters {
  double dt_first = kDefaultDtFirstSeconds;
  double dt_later = kDefaultDtLaterSeconds;
  double solver_deadline_seconds = 0.009;
  int max_iterations = 400;
  double solver_absolute_tolerance = 1.0e-5;
  double solver_relative_tolerance = 1.0e-5;
  std::array<double, 3> q_xy{500.0, 100.0, 100.0};
  std::array<double, 3> s_xy{1000.0, 300.0, 300.0};
  std::array<double, 3> q_z{100.0, 10.0, 10.0};
  std::array<double, 3> s_z{100.0, 10.0, 10.0};
  double jerk_weight_xy = 0.0;
  double jerk_rate_weight_xy = 0.0;
  double jerk_weight_z = 0.0;
  double jerk_rate_weight_z = 0.0;
  double max_speed_xy = 2.0;
  double max_acceleration_xy = 2.0;
  double max_jerk_xy = 2.0;
  double max_jerk_rate_xy = 5.0;
  double max_speed_z = 2.0;
  double max_acceleration_z = 2.0;
  double max_jerk_z = 50.0;
  double max_jerk_rate_z = 5.0;
  double gravity_m_s2 = 9.80665;
  double max_tilt_rad = 0.7853981633974483;
  double min_collective_specific_force_m_s2 = 1.0;
  double max_collective_specific_force_m_s2 = 16.0;
};

}  // namespace uav_mpc
