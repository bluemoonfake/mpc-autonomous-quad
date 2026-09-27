#include "safety/fallback.hpp"

#include <algorithm>
#include <cmath>

namespace mpc_controller::safety {

Fallback::Fallback(FallbackConfig config) noexcept : config_(config) {}

translational::Vector3 Fallback::command(
  const translational::MeasuredState &measured, const translational::ReferencePoint &reference
) const noexcept {
  translational::Vector3 output{
    -config_.velocity_gain * measured.velocity[0],
    -config_.velocity_gain * measured.velocity[1],
    config_.position_gain_z * (reference.position[2] - measured.position[2]) -
      config_.velocity_gain * measured.velocity[2]
  };

  const double horizontal_acceleration = std::hypot(output[0], output[1]);
  if (horizontal_acceleration > config_.max_acceleration_xy) {
    const double scale = config_.max_acceleration_xy / horizontal_acceleration;
    output[0] *= scale;
    output[1] *= scale;
  }
  output[2] = std::clamp(output[2], -config_.max_acceleration_z, config_.max_acceleration_z);
  return output;
}

}  // namespace mpc_controller::safety
