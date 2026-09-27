#pragma once

#include "mpc/linear_mpc.hpp"
#include "safety/fallback.hpp"

namespace mpc_controller::application {

using RecoveryConfig = safety::FallbackConfig;

struct ControlOutput {
  translational::UpdateResult result{};
  translational::Vector3 command{};
  bool recovery_active = false;
};

class ControlRuntime final {
public:
  ControlRuntime(const translational::Config &config, const RecoveryConfig &recovery);

  void reset() noexcept;

  ControlOutput update(
    const translational::MeasuredState &measured,
    const translational::ReferenceHorizon &horizon,
    const translational::ReferencePoint &reference
  );

private:
  translational::TranslationalMpc controller_;
  safety::Fallback fallback_;
};

}  // namespace mpc_controller::application
