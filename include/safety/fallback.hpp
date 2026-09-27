#pragma once

#include "mpc/linear_mpc.hpp"

namespace mpc_controller::safety {

struct FallbackConfig {
  double velocity_gain = 1.0;
  double position_gain_z = 0.5;
  double max_acceleration_xy = 2.5;
  double max_acceleration_z = 1.5;
};

class Fallback final {
public:
  explicit Fallback(FallbackConfig config) noexcept;

  [[nodiscard]] translational::Vector3 command(
    const translational::MeasuredState &measured, const translational::ReferencePoint &reference
  ) const noexcept;

private:
  FallbackConfig config_;
};

}  // namespace mpc_controller::safety
