#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <optional>
#include <utility>
#include <vector>

#include "types.hpp"

namespace mpc_controller::reference {

inline constexpr std::size_t kAxisCount = 3;
inline constexpr std::size_t kHorizonLength = types::kHorizonLength;

using Vector3 = std::array<double, kAxisCount>;

struct TrackingLimits {
  double max_speed_xy = 0.0;
  double max_speed_z = 0.0;
  double max_acceleration_xy = 0.0;
  double max_acceleration_z = 0.0;
  double max_control_rate_xy = 0.0;
  double max_control_rate_z = 0.0;
};

struct Point {
  double time_from_start = 0.0;
  Vector3 position{};
  Vector3 velocity{};
  Vector3 acceleration{};
  double yaw = 0.0;
  double yaw_rate = 0.0;
};

struct Trajectory {
  double header_time_seconds = 0.0;
  bool hold_after_end = false;
  std::vector<Point> points;
  TrackingLimits limits{};
};

struct Horizon {
  TrackingLimits limits{};
  Point current{};
  std::array<Point, kHorizonLength> points{};
};

inline bool finite(const Vector3 &value) noexcept {
  return std::all_of(value.begin(), value.end(), [](double item) { return std::isfinite(item); });
}

inline bool finite(const Point &point) noexcept {
  return std::isfinite(point.time_from_start) && point.time_from_start >= 0.0 &&
         finite(point.position) && finite(point.velocity) && finite(point.acceleration) &&
         std::isfinite(point.yaw) && std::isfinite(point.yaw_rate);
}

inline bool finite(const TrackingLimits &limits) noexcept {
  const std::array values{
    limits.max_speed_xy,
    limits.max_speed_z,
    limits.max_acceleration_xy,
    limits.max_acceleration_z,
    limits.max_control_rate_xy,
    limits.max_control_rate_z
  };
  return std::all_of(values.begin(), values.end(), [](double value) {
    return std::isfinite(value) && value >= 0.0;
  });
}

inline bool isValidTrajectory(const Trajectory &trajectory) noexcept {
  if (!std::isfinite(trajectory.header_time_seconds) || !finite(trajectory.limits) ||
      trajectory.points.empty()) {
    return false;
  }
  for (std::size_t index = 0; index < trajectory.points.size(); ++index) {
    if (!finite(trajectory.points[index])) {
      return false;
    }
    if (index > 0 &&
        trajectory.points[index].time_from_start <= trajectory.points[index - 1].time_from_start) {
      return false;
    }
  }
  return true;
}

class ValidatedTrajectory final {
public:
  ValidatedTrajectory() = default;

  explicit ValidatedTrajectory(Trajectory trajectory) {
    assign(std::move(trajectory));
  }

  bool assign(Trajectory trajectory) {
    if (!isValidTrajectory(trajectory)) {
      trajectory_.reset();
      return false;
    }
    trajectory_ = std::move(trajectory);
    return true;
  }

  void reset() noexcept {
    trajectory_.reset();
  }

  bool valid() const noexcept {
    return trajectory_.has_value();
  }

  const Trajectory &get() const noexcept {
    return *trajectory_;
  }

private:
  std::optional<Trajectory> trajectory_;
};

class TrajectoryResampler final {
public:
  static double shortestAngle(double from, double to) noexcept {
    return std::atan2(std::sin(to - from), std::cos(to - from));
  }

  static bool validTrajectory(const Trajectory &trajectory) noexcept {
    return isValidTrajectory(trajectory);
  }

  static bool sampleAt(
    const Trajectory &trajectory, double time_from_start, Point &output
  ) noexcept {
    if (!validTrajectory(trajectory)) {
      return false;
    }
    return sampleValidated(trajectory, time_from_start, output);
  }

  static bool sampleAt(
    const ValidatedTrajectory &trajectory, double time_from_start, Point &output
  ) noexcept {
    if (!trajectory.valid()) {
      return false;
    }
    return sampleValidated(trajectory.get(), time_from_start, output);
  }

  static bool sampleHorizon(
    const Trajectory &trajectory,
    double trajectory_age_seconds,
    double dt_first,
    double dt_later,
    Horizon &horizon
  ) noexcept {
    if (!validTrajectory(trajectory)) {
      return false;
    }
    horizon.limits = trajectory.limits;
    return sampleValidatedHorizon(trajectory, trajectory_age_seconds, dt_first, dt_later, horizon);
  }

  static bool sampleHorizon(
    const ValidatedTrajectory &trajectory,
    double trajectory_age_seconds,
    double dt_first,
    double dt_later,
    Horizon &horizon
  ) noexcept {
    if (!trajectory.valid()) {
      return false;
    }
    horizon.limits = trajectory.get().limits;
    return sampleValidatedHorizon(
      trajectory.get(), trajectory_age_seconds, dt_first, dt_later, horizon
    );
  }

  static bool buildHorizon(
    const Trajectory &trajectory,
    double trajectory_age_seconds,
    double dt_first,
    double dt_later,
    Horizon &horizon
  ) noexcept {
    return sampleHorizon(trajectory, trajectory_age_seconds, dt_first, dt_later, horizon);
  }

  static bool buildHorizon(
    const ValidatedTrajectory &trajectory,
    double trajectory_age_seconds,
    double dt_first,
    double dt_later,
    Horizon &horizon
  ) noexcept {
    return sampleHorizon(trajectory, trajectory_age_seconds, dt_first, dt_later, horizon);
  }

private:
  static bool sampleValidated(
    const Trajectory &trajectory, double time_from_start, Point &output
  ) noexcept {
    if (!std::isfinite(time_from_start)) {
      return false;
    }
    if (time_from_start <= trajectory.points.front().time_from_start) {
      output = trajectory.points.front();
      return true;
    }
    if (time_from_start >= trajectory.points.back().time_from_start) {
      output = trajectory.points.back();
      if (trajectory.hold_after_end) {
        output.velocity = {0.0, 0.0, 0.0};
        output.acceleration = {0.0, 0.0, 0.0};
        output.yaw_rate = 0.0;
      }
      return true;
    }

    const auto it = std::lower_bound(
      trajectory.points.begin(),
      trajectory.points.end(),
      time_from_start,
      [](const Point &point, double target) { return point.time_from_start < target; }
    );
    if (it == trajectory.points.begin()) {
      output = *it;
      return true;
    }
    const auto &previous = *(it - 1);
    const auto &next = *it;
    const double delta_t = next.time_from_start - previous.time_from_start;
    if (delta_t <= 1.0e-6) {
      output = next;
      return true;
    }

    const double fraction =
      std::clamp((time_from_start - previous.time_from_start) / delta_t, 0.0, 1.0);
    output.time_from_start = time_from_start;
    for (std::size_t axis = 0; axis < kAxisCount; ++axis) {
      output.position[axis] =
        previous.position[axis] + fraction * (next.position[axis] - previous.position[axis]);
      output.velocity[axis] =
        previous.velocity[axis] + fraction * (next.velocity[axis] - previous.velocity[axis]);
      output.acceleration[axis] =
        previous.acceleration[axis] +
        fraction * (next.acceleration[axis] - previous.acceleration[axis]);
    }
    output.yaw = previous.yaw + fraction * shortestAngle(previous.yaw, next.yaw);
    output.yaw_rate = previous.yaw_rate + fraction * (next.yaw_rate - previous.yaw_rate);
    return true;
  }

  static bool sampleValidatedHorizon(
    const Trajectory &trajectory,
    double trajectory_age_seconds,
    double dt_first,
    double dt_later,
    Horizon &horizon
  ) noexcept {
    if (!std::isfinite(trajectory_age_seconds) || trajectory_age_seconds < 0.0 ||
        !std::isfinite(dt_first) || dt_first <= 0.0 || !std::isfinite(dt_later) ||
        dt_later <= 0.0) {
      return false;
    }

    double stage_time = trajectory_age_seconds;
    if (!sampleValidated(trajectory, stage_time, horizon.current)) {
      return false;
    }
    for (std::size_t step = 0; step < kHorizonLength; ++step) {
      stage_time += (step == 0) ? dt_first : dt_later;
      if (!sampleValidated(trajectory, stage_time, horizon.points[step])) {
        return false;
      }
    }
    return true;
  }
};

// Keep rolling references so delayed measurements can be compared at their source time.
// Storage is allocated by reference callbacks; sampling performs no allocation.
class ReferenceHistory final {
public:
  void push(ValidatedTrajectory trajectory) {
    entries_[next_] = std::move(trajectory);
    next_ = (next_ + 1) % entries_.size();
  }

  void reset() noexcept {
    for (auto &entry : entries_) {
      entry.reset();
    }
    next_ = 0;
  }

  bool sample(double timestamp_seconds, Point &output) const noexcept {
    for (std::size_t offset = 0; offset < entries_.size(); ++offset) {
      const auto &entry = entries_[(next_ + entries_.size() - 1 - offset) % entries_.size()];
      if (sampleCovered(entry, timestamp_seconds, output)) {
        return true;
      }
    }
    return false;
  }

  static bool sampleCovered(
    const ValidatedTrajectory &trajectory, double timestamp_seconds, Point &output
  ) noexcept {
    if (!trajectory.valid() || !std::isfinite(timestamp_seconds)) {
      return false;
    }
    const auto &value = trajectory.get();
    const double elapsed = timestamp_seconds - value.header_time_seconds;
    if (elapsed < value.points.front().time_from_start ||
        elapsed > value.points.back().time_from_start) {
      return false;
    }
    return TrajectoryResampler::sampleAt(trajectory, elapsed, output);
  }

private:
  std::array<ValidatedTrajectory, 64> entries_{};
  std::size_t next_ = 0;
};

}  // namespace mpc_controller::reference
