#pragma once

#include <chrono>
#include <cmath>
#include <cstdint>

namespace mpc_controller::input_timing {

using SteadyClock = std::chrono::steady_clock;

inline double ageSeconds(
  SteadyClock::time_point now, SteadyClock::time_point received_at
) noexcept {
  return std::chrono::duration<double>(now - received_at).count();
}

struct ClockSample {
  std::int64_t ros_time_ns = 0;
  SteadyClock::time_point steady_time{};
};

// Compare local ROS and steady elapsed time; header stamps remain in the ROS time domain.
inline bool rosTimeDiscontinuous(
  const ClockSample &previous, const ClockSample &current, double tolerance_seconds
) noexcept {
  const double ros_elapsed_seconds =
    static_cast<double>(current.ros_time_ns - previous.ros_time_ns) * 1.0e-9;
  const double steady_elapsed_seconds = ageSeconds(current.steady_time, previous.steady_time);
  return ros_elapsed_seconds < 0.0 ||
         std::abs(ros_elapsed_seconds - steady_elapsed_seconds) > tolerance_seconds;
}

}  // namespace mpc_controller::input_timing
