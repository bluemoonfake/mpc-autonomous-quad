#include "safety/control_runtime.hpp"

namespace mpc_controller::application {

ControlRuntime::ControlRuntime(const translational::Config &config, const RecoveryConfig &recovery)
  : controller_(config), fallback_(recovery) {}

void ControlRuntime::reset() noexcept {
  controller_.reset();
}

ControlOutput ControlRuntime::update(
  const translational::MeasuredState &measured,
  const translational::ReferenceHorizon &horizon,
  const translational::ReferencePoint &reference
) {
  ControlOutput output;
  output.result = controller_.update(measured, horizon);
  if (output.result.valid) {
    output.command = output.result.control;
    output.command[0] -= measured.disturbance_enu_m_s2[0];
    output.command[1] -= measured.disturbance_enu_m_s2[1];
    return output;
  }

  output.command = fallback_.command(measured, reference);
  output.recovery_active = true;
  controller_.reset();
  return output;
}

}  // namespace mpc_controller::application
