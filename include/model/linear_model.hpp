#pragma once

#include <Eigen/Core>

#include "types.hpp"

namespace uav_mpc::model {

using StateMatrix = Eigen::Matrix<double, kStateDimension, kStateDimension>;
using InputMatrix = Eigen::Matrix<double, kStateDimension, kInputDimension>;

// Exact zero-order-hold discretization of p_dot=v, v_dot=a, a_dot=u,
// where u is jerk in m/s^3 and dt is in seconds.
[[nodiscard]] StateMatrix stateTransition(double dt_seconds) noexcept;
[[nodiscard]] InputMatrix inputTransition(double dt_seconds) noexcept;

}  // namespace uav_mpc::model
