#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <optional>
#include <vector>

namespace mpc_controller::mission {

class TrajectoryCurve final {
public:
  struct State {
    std::array<double, 3> position{0.0, 0.0, 0.0};
    std::array<double, 3> velocity{0.0, 0.0, 0.0};
    std::array<double, 3> acceleration{0.0, 0.0, 0.0};
  };

  struct Sample : State {
    std::array<double, 3> jerk{0.0, 0.0, 0.0};
  };

  struct Limits {
    double max_speed_xy_m_s = 18.0;
    double max_speed_z_m_s = 3.0;
    double max_acceleration_xy_m_s2 = 6.0;
    double max_acceleration_z_m_s2 = 5.0;
    double max_jerk_xy_m_s3 = 8.0;
    double max_jerk_z_m_s3 = 4.0;
  };

  // Plan in seconds and SI units: jerk-limited straight-line cruise for rest-to-rest
  // states, otherwise a quintic matching the supplied boundary derivatives.
  static std::optional<TrajectoryCurve> create(
    const State &start, const State &end, double initial_duration_seconds, const Limits &limits
  ) noexcept;

  Sample sample(double elapsed_seconds) const noexcept;
  double durationSeconds() const noexcept {
    return duration_seconds_;
  }
  bool withinLimits() const noexcept;

private:
  using Coefficients = std::array<std::array<double, 3>, 6>;
  struct CruiseProfile {
    std::array<double, 3> direction{};
    std::array<double, 7> phase_seconds{};
    double jerk_m_s3 = 0.0;
  };

  TrajectoryCurve(
    State start, State end, double duration_seconds, Coefficients coefficients, Limits limits
  ) noexcept
    : start_(start),
      end_(end),
      duration_seconds_(duration_seconds),
      coefficients_(coefficients),
      limits_(limits) {}

  static TrajectoryCurve make(
    const State &start, const State &end, double duration_seconds, const Limits &limits
  ) noexcept;
  static std::optional<TrajectoryCurve> makeRestToRest(
    const State &start, const State &end, double minimum_duration_seconds, const Limits &limits
  ) noexcept;
  Sample sampleCruiseProfile(double elapsed_seconds) const noexcept;
  double derivativeBound(std::size_t axis, std::size_t derivative_order) const noexcept;

  State start_;
  State end_;
  double duration_seconds_ = 0.0;
  Coefficients coefficients_{};
  Limits limits_;
  CruiseProfile cruise_profile_;
};

namespace trajectory_detail {

inline bool finite(const TrajectoryCurve::State &state) noexcept {
  for (const auto &values : {state.position, state.velocity, state.acceleration}) {
    for (const double value : values) {
      if (!std::isfinite(value)) {
        return false;
      }
    }
  }
  return true;
}

inline bool positiveFinite(double value) noexcept {
  return std::isfinite(value) && value > 0.0;
}

inline bool validLimits(const TrajectoryCurve::Limits &limits) noexcept {
  return positiveFinite(limits.max_speed_xy_m_s) && positiveFinite(limits.max_speed_z_m_s) &&
         positiveFinite(limits.max_acceleration_xy_m_s2) &&
         positiveFinite(limits.max_acceleration_z_m_s2) &&
         positiveFinite(limits.max_jerk_xy_m_s3) && positiveFinite(limits.max_jerk_z_m_s3);
}

inline bool atRest(const TrajectoryCurve::State &state) noexcept {
  return state.velocity == std::array<double, 3>{} && state.acceleration == std::array<double, 3>{};
}

inline double pathLimit(double horizontal, double vertical, double max_xy, double max_z) noexcept {
  if (horizontal == 0.0) {
    return max_z / vertical;
  }
  if (vertical == 0.0) {
    return max_xy / horizontal;
  }
  return std::min(max_xy / horizontal, max_z / vertical);
}

// Symmetric seven-phase S-curve: +jerk, constant acceleration, -jerk,
// cruise, -jerk, constant deceleration, +jerk. Zero-length phases are allowed.
inline std::array<double, 7> cruisePhaseTimes(
  double distance_m, double speed_m_s, double acceleration_m_s2, double jerk_m_s3
) noexcept {
  double jerk_time = std::min(acceleration_m_s2 / jerk_m_s3, std::sqrt(speed_m_s / jerk_m_s3));
  double acceleration_time = std::max(0.0, speed_m_s / acceleration_m_s2 - jerk_time);
  const double ramp_time = 2.0 * jerk_time + acceleration_time;
  double cruise_time = std::max(0.0, distance_m / speed_m_s - ramp_time);
  if (distance_m < speed_m_s * ramp_time) {
    const double full_acceleration_distance =
      2.0 * acceleration_m_s2 * std::pow(acceleration_m_s2 / jerk_m_s3, 2);
    if (distance_m < full_acceleration_distance) {
      jerk_time = std::cbrt(distance_m / (2.0 * jerk_m_s3));
      acceleration_time = 0.0;
    } else {
      jerk_time = acceleration_m_s2 / jerk_m_s3;
      acceleration_time = std::max(
        0.0,
        0.5 * (std::sqrt(jerk_time * jerk_time + 4.0 * distance_m / acceleration_m_s2) -
               3.0 * jerk_time)
      );
    }
    cruise_time = 0.0;
  }
  return {
    jerk_time, acceleration_time, jerk_time, cruise_time, jerk_time, acceleration_time, jerk_time
  };
}

using Polynomial = std::array<double, 6>;

inline double evaluate(const Polynomial &polynomial, std::size_t degree, double time) noexcept {
  double value = polynomial[degree];
  for (std::size_t power = degree; power > 0U; --power) {
    value = value * time + polynomial[power - 1U];
  }
  return value;
}

inline void appendRoot(std::vector<double> &roots, double root, double lower, double upper) {
  constexpr double tolerance = 1e-9;
  if (!std::isfinite(root) || root < lower - tolerance || root > upper + tolerance) {
    return;
  }
  root = std::clamp(root, lower, upper);
  for (const double existing : roots) {
    if (std::abs(existing - root) <= 1e-7) {
      return;
    }
  }
  roots.push_back(root);
}

inline void findRoots(
  const Polynomial &polynomial,
  std::size_t degree,
  double lower,
  double upper,
  std::vector<double> &roots
) {
  while (degree > 0U && std::abs(polynomial[degree]) <= 1e-12) {
    --degree;
  }
  if (degree == 0U) {
    return;
  }
  if (degree == 1U) {
    appendRoot(roots, -polynomial[0] / polynomial[1], lower, upper);
    return;
  }
  if (degree == 2U) {
    const double a = polynomial[2];
    const double b = polynomial[1];
    const double c = polynomial[0];
    const double discriminant = b * b - 4.0 * a * c;
    if (discriminant < 0.0) {
      return;
    }
    const double root = std::sqrt(std::max(0.0, discriminant));
    appendRoot(roots, (-b - root) / (2.0 * a), lower, upper);
    appendRoot(roots, (-b + root) / (2.0 * a), lower, upper);
    return;
  }

  Polynomial derivative{};
  for (std::size_t power = 1U; power <= degree; ++power) {
    derivative[power - 1U] = static_cast<double>(power) * polynomial[power];
  }
  std::vector<double> critical_points;
  findRoots(derivative, degree - 1U, lower, upper, critical_points);

  std::vector<double> points{lower};
  points.insert(points.end(), critical_points.begin(), critical_points.end());
  points.push_back(upper);
  std::sort(points.begin(), points.end());
  for (std::size_t index = 0U; index + 1U < points.size(); ++index) {
    double left = points[index];
    double right = points[index + 1U];
    double left_value = evaluate(polynomial, degree, left);
    double right_value = evaluate(polynomial, degree, right);
    if (std::abs(left_value) <= 1e-10) {
      appendRoot(roots, left, lower, upper);
    }
    if (std::abs(right_value) <= 1e-10) {
      appendRoot(roots, right, lower, upper);
    }
    if (left_value * right_value >= 0.0) {
      continue;
    }
    for (std::size_t iteration = 0U; iteration < 64U; ++iteration) {
      const double middle = 0.5 * (left + right);
      const double middle_value = evaluate(polynomial, degree, middle);
      if (std::abs(middle_value) <= 1e-12) {
        left_value = middle_value;
        right_value = middle_value;
        break;
      }
      if (left_value * middle_value <= 0.0) {
        right = middle;
        right_value = middle_value;
      } else {
        left = middle;
        left_value = middle_value;
      }
    }
    appendRoot(roots, 0.5 * (left + right), lower, upper);
  }
}

}  // namespace trajectory_detail

inline std::optional<TrajectoryCurve> TrajectoryCurve::create(
  const State &start, const State &end, double initial_duration_seconds, const Limits &limits
) noexcept {
  if (!trajectory_detail::finite(start) || !trajectory_detail::finite(end) ||
      !trajectory_detail::validLimits(limits) ||
      !trajectory_detail::positiveFinite(initial_duration_seconds)) {
    return std::nullopt;
  }

  double duration = std::max(initial_duration_seconds, 0.05);
  if (trajectory_detail::atRest(start) && trajectory_detail::atRest(end)) {
    if (auto curve = makeRestToRest(start, end, duration, limits)) {
      return curve;
    }
  }
  for (std::size_t attempt = 0; attempt < 160U; ++attempt) {
    auto curve = make(start, end, duration, limits);
    if (curve.withinLimits()) {
      return curve;
    }
    duration *= 1.15;
    if (!std::isfinite(duration) || duration > 3600.0) {
      break;
    }
  }
  return std::nullopt;
}

inline std::optional<TrajectoryCurve> TrajectoryCurve::makeRestToRest(
  const State &start, const State &end, double minimum_duration_seconds, const Limits &limits
) noexcept {
  CruiseProfile profile;
  for (std::size_t axis = 0; axis < 3U; ++axis) {
    profile.direction[axis] = end.position[axis] - start.position[axis];
  }
  const double distance =
    std::hypot(profile.direction[0], profile.direction[1], profile.direction[2]);
  if (!std::isfinite(distance) || distance <= 1e-9) {
    return std::nullopt;
  }
  for (double &component : profile.direction) {
    component /= distance;
  }
  const double horizontal = std::hypot(profile.direction[0], profile.direction[1]);
  const double vertical = std::abs(profile.direction[2]);
  const double speed = trajectory_detail::pathLimit(
    horizontal, vertical, limits.max_speed_xy_m_s, limits.max_speed_z_m_s
  );
  const double acceleration = trajectory_detail::pathLimit(
    horizontal, vertical, limits.max_acceleration_xy_m_s2, limits.max_acceleration_z_m_s2
  );
  profile.jerk_m_s3 = trajectory_detail::pathLimit(
    horizontal, vertical, limits.max_jerk_xy_m_s3, limits.max_jerk_z_m_s3
  );
  profile.phase_seconds =
    trajectory_detail::cruisePhaseTimes(distance, speed, acceleration, profile.jerk_m_s3);
  double duration = 0.0;
  for (const double phase : profile.phase_seconds) {
    duration += phase;
  }
  const double time_scale = std::max(1.0, minimum_duration_seconds / duration);
  for (double &phase : profile.phase_seconds) {
    phase *= time_scale;
  }
  profile.jerk_m_s3 /= time_scale * time_scale * time_scale;
  if (!trajectory_detail::positiveFinite(duration * time_scale) ||
      !trajectory_detail::positiveFinite(profile.jerk_m_s3)) {
    return std::nullopt;
  }
  TrajectoryCurve curve(start, end, duration * time_scale, {}, limits);
  curve.cruise_profile_ = profile;
  return curve.withinLimits() ? std::optional<TrajectoryCurve>(curve) : std::nullopt;
}

inline TrajectoryCurve TrajectoryCurve::make(
  const State &start, const State &end, double duration_seconds, const Limits &limits
) noexcept {
  Coefficients coefficients{};
  const double t = duration_seconds;
  const double t2 = t * t;
  const double t3 = t2 * t;
  const double t4 = t3 * t;
  const double t5 = t4 * t;

  for (std::size_t axis = 0; axis < 3U; ++axis) {
    const double delta_position = end.position[axis] - start.position[axis] -
                                  start.velocity[axis] * t - 0.5 * start.acceleration[axis] * t2;
    const double delta_velocity =
      end.velocity[axis] - start.velocity[axis] - start.acceleration[axis] * t;
    const double delta_acceleration = end.acceleration[axis] - start.acceleration[axis];

    coefficients[0][axis] = start.position[axis];
    coefficients[1][axis] = start.velocity[axis];
    coefficients[2][axis] = 0.5 * start.acceleration[axis];
    coefficients[3][axis] =
      (10.0 * delta_position - 4.0 * delta_velocity * t + 0.5 * delta_acceleration * t2) / t3;
    coefficients[4][axis] =
      (-15.0 * delta_position + 7.0 * delta_velocity * t - delta_acceleration * t2) / t4;
    coefficients[5][axis] =
      (6.0 * delta_position - 3.0 * delta_velocity * t + 0.5 * delta_acceleration * t2) / t5;
  }

  return TrajectoryCurve(start, end, duration_seconds, coefficients, limits);
}

inline TrajectoryCurve::Sample TrajectoryCurve::sample(double elapsed_seconds) const noexcept {
  if (elapsed_seconds <= 0.0) {
    Sample output;
    static_cast<State &>(output) = start_;
    return output;
  }
  if (elapsed_seconds >= duration_seconds_) {
    Sample output;
    static_cast<State &>(output) = end_;
    return output;
  }
  if (cruise_profile_.jerk_m_s3 > 0.0) {
    return sampleCruiseProfile(elapsed_seconds);
  }

  Sample output;
  const double t = elapsed_seconds;
  for (std::size_t axis = 0; axis < 3U; ++axis) {
    const auto &c = coefficients_;
    output.position[axis] =
      c[0][axis] +
      t * (c[1][axis] + t * (c[2][axis] + t * (c[3][axis] + t * (c[4][axis] + t * c[5][axis]))));
    output.velocity[axis] =
      c[1][axis] + t * (2.0 * c[2][axis] +
                        t * (3.0 * c[3][axis] + t * (4.0 * c[4][axis] + t * 5.0 * c[5][axis])));
    output.acceleration[axis] =
      2.0 * c[2][axis] + t * (6.0 * c[3][axis] + t * (12.0 * c[4][axis] + t * 20.0 * c[5][axis]));
    output.jerk[axis] = 6.0 * c[3][axis] + t * (24.0 * c[4][axis] + t * 60.0 * c[5][axis]);
  }
  return output;
}

inline TrajectoryCurve::Sample TrajectoryCurve::sampleCruiseProfile(double elapsed_seconds
) const noexcept {
  constexpr std::array<double, 7> kJerkSigns{1.0, 0.0, -1.0, 0.0, -1.0, 0.0, 1.0};
  double position = 0.0;
  double velocity = 0.0;
  double acceleration = 0.0;
  double jerk = 0.0;
  for (std::size_t phase = 0; phase < kJerkSigns.size(); ++phase) {
    const double dt = std::min(elapsed_seconds, cruise_profile_.phase_seconds[phase]);
    jerk = kJerkSigns[phase] * cruise_profile_.jerk_m_s3;
    position += dt * (velocity + dt * (0.5 * acceleration + dt * jerk / 6.0));
    velocity += dt * (acceleration + 0.5 * dt * jerk);
    acceleration += dt * jerk;
    elapsed_seconds -= dt;
    if (elapsed_seconds <= 0.0) {
      break;
    }
  }
  Sample output;
  for (std::size_t axis = 0; axis < 3U; ++axis) {
    const double direction = cruise_profile_.direction[axis];
    output.position[axis] = start_.position[axis] + direction * position;
    output.velocity[axis] = direction * velocity;
    output.acceleration[axis] = direction * acceleration;
    output.jerk[axis] = direction * jerk;
  }
  return output;
}

inline double TrajectoryCurve::derivativeBound(std::size_t axis, std::size_t derivative_order)
  const noexcept {
  if (axis >= 3U || derivative_order == 0U || derivative_order > 3U) {
    return 0.0;
  }
  if (cruise_profile_.jerk_m_s3 > 0.0) {
    const double acceleration = cruise_profile_.jerk_m_s3 * cruise_profile_.phase_seconds[0];
    const double speed =
      acceleration * (cruise_profile_.phase_seconds[0] + cruise_profile_.phase_seconds[1]);
    const std::array<double, 3> bounds{speed, acceleration, cruise_profile_.jerk_m_s3};
    return std::abs(cruise_profile_.direction[axis]) * bounds[derivative_order - 1U];
  }

  trajectory_detail::Polynomial derivative{};
  const auto &coefficients = coefficients_;
  const std::size_t degree = 5U - derivative_order;
  for (std::size_t power = derivative_order; power < 6U; ++power) {
    double factor = 1.0;
    for (std::size_t term = 0; term < derivative_order; ++term) {
      factor *= static_cast<double>(power - term);
    }
    derivative[power - derivative_order] = coefficients[power][axis] * factor;
  }

  std::vector<double> critical_points;
  if (degree > 0U) {
    trajectory_detail::Polynomial slope{};
    for (std::size_t power = 1U; power <= degree; ++power) {
      slope[power - 1U] = static_cast<double>(power) * derivative[power];
    }
    trajectory_detail::findRoots(slope, degree - 1U, 0.0, duration_seconds_, critical_points);
  }

  double bound = std::max(
    std::abs(trajectory_detail::evaluate(derivative, degree, 0.0)),
    std::abs(trajectory_detail::evaluate(derivative, degree, duration_seconds_))
  );
  for (const double time : critical_points) {
    bound = std::max(bound, std::abs(trajectory_detail::evaluate(derivative, degree, time)));
  }
  return bound;
}

inline bool TrajectoryCurve::withinLimits() const noexcept {
  const double speed_xy = std::hypot(derivativeBound(0U, 1U), derivativeBound(1U, 1U));
  bool speed_ok = (speed_xy <= limits_.max_speed_xy_m_s + 1.0e-9);
  if (!speed_ok) {
    speed_ok = true;
    constexpr std::size_t kSamples = 32U;
    for (std::size_t i = 0U; i <= kSamples; ++i) {
      const double t = duration_seconds_ * static_cast<double>(i) / static_cast<double>(kSamples);
      const auto s = sample(t);
      if (std::hypot(s.velocity[0], s.velocity[1]) > limits_.max_speed_xy_m_s + 1.0e-6) {
        speed_ok = false;
        break;
      }
    }
  }

  const double acceleration_xy = std::hypot(derivativeBound(0U, 2U), derivativeBound(1U, 2U));
  bool acc_ok = (acceleration_xy <= limits_.max_acceleration_xy_m_s2 + 1.0e-9);
  if (!acc_ok) {
    acc_ok = true;
    constexpr std::size_t kSamples = 32U;
    for (std::size_t i = 0U; i <= kSamples; ++i) {
      const double t = duration_seconds_ * static_cast<double>(i) / static_cast<double>(kSamples);
      const auto s = sample(t);
      if (std::hypot(s.acceleration[0], s.acceleration[1]) >
          limits_.max_acceleration_xy_m_s2 + 1.0e-6) {
        acc_ok = false;
        break;
      }
    }
  }

  const double jerk_xy = std::hypot(derivativeBound(0U, 3U), derivativeBound(1U, 3U));
  bool jerk_ok = (jerk_xy <= limits_.max_jerk_xy_m_s3 + 1.0e-9);
  if (!jerk_ok) {
    jerk_ok = true;
    constexpr std::size_t kSamples = 32U;
    for (std::size_t i = 0U; i <= kSamples; ++i) {
      const double t = duration_seconds_ * static_cast<double>(i) / static_cast<double>(kSamples);
      const auto s = sample(t);
      if (std::hypot(s.jerk[0], s.jerk[1]) > limits_.max_jerk_xy_m_s3 + 1.0e-6) {
        jerk_ok = false;
        break;
      }
    }
  }

  return speed_ok && derivativeBound(2U, 1U) <= limits_.max_speed_z_m_s + 1.0e-6 && acc_ok &&
         derivativeBound(2U, 2U) <= limits_.max_acceleration_z_m_s2 + 1.0e-6 && jerk_ok &&
         derivativeBound(2U, 3U) <= limits_.max_jerk_z_m_s3 + 1.0e-6;
}

}  // namespace mpc_controller::mission
