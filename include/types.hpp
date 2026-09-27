#pragma once

#include <array>
#include <cstddef>

#include <Eigen/Core>

namespace uav_mpc {

inline constexpr std::size_t kAxisCount = 3;
inline constexpr std::size_t kStateDimension = 9;
inline constexpr std::size_t kInputDimension = 3;
inline constexpr std::size_t kHorizonLength = 30;

using Vector3 = std::array<double, kAxisCount>;
using StateVector = Eigen::Matrix<double, kStateDimension, 1>;
using InputVector = Eigen::Matrix<double, kInputDimension, 1>;

}  // namespace uav_mpc

// Compatibility constants for the existing ROS package namespace. The core
// namespace can migrate independently from generated mpc_controller messages.
namespace mpc_controller::types {

inline constexpr std::size_t kStateDimension = uav_mpc::kStateDimension;
inline constexpr std::size_t kInputDimension = uav_mpc::kInputDimension;
inline constexpr std::size_t kHorizonLength = uav_mpc::kHorizonLength;

}  // namespace mpc_controller::types
