#include "safety/input_timing.hpp"

#include <chrono>

#include <gtest/gtest.h>

namespace {

using mpc_controller::input_timing::ageSeconds;
using mpc_controller::input_timing::ClockSample;
using mpc_controller::input_timing::rosTimeDiscontinuous;
using mpc_controller::input_timing::SteadyClock;
using namespace std::chrono_literals;

constexpr double kJumpToleranceSeconds = 0.1;

TEST(InputTiming, ForwardRosJumpDoesNotMakeFreshInputsOld) {
  const ClockSample received{100000000000LL, SteadyClock::time_point{}};
  const ClockSample now{102020000000LL, received.steady_time + 20ms};

  EXPECT_NEAR(ageSeconds(now.steady_time, received.steady_time), 0.02, 1.0e-12);
  EXPECT_LT(ageSeconds(now.steady_time, received.steady_time), 0.25);
  EXPECT_LT(ageSeconds(now.steady_time, received.steady_time), 1.5);
  EXPECT_TRUE(rosTimeDiscontinuous(received, now, kJumpToleranceSeconds));
}

TEST(InputTiming, BackwardRosJumpCannotKeepAnOldSetpointFresh) {
  const ClockSample received{100000000000LL, SteadyClock::time_point{}};
  const ClockSample now{98600000000LL, received.steady_time + 600ms};

  EXPECT_NEAR(ageSeconds(now.steady_time, received.steady_time), 0.6, 1.0e-12);
  EXPECT_GT(ageSeconds(now.steady_time, received.steady_time), 0.5);
  EXPECT_TRUE(rosTimeDiscontinuous(received, now, kJumpToleranceSeconds));
}

TEST(InputTiming, EqualClockProgressIncludingLongCallbackGapsIsContinuous) {
  const ClockSample before{100000000000LL, SteadyClock::time_point{}};
  const ClockSample after{105000000000LL, before.steady_time + 5s};

  EXPECT_FALSE(rosTimeDiscontinuous(before, after, kJumpToleranceSeconds));
}

TEST(InputTiming, SmallClockSamplingSkewDoesNotTriggerReset) {
  const ClockSample before{100000000000LL, SteadyClock::time_point{}};
  const ClockSample after{100021000000LL, before.steady_time + 20ms};

  EXPECT_FALSE(rosTimeDiscontinuous(before, after, kJumpToleranceSeconds));
}

TEST(InputTiming, DetectsBackwardStepsSmallerThanTolerance) {
  const ClockSample before{100000000000LL, SteadyClock::time_point{}};
  const ClockSample after{99999000000LL, before.steady_time + 10ms};

  EXPECT_TRUE(rosTimeDiscontinuous(before, after, kJumpToleranceSeconds));
}

TEST(InputTiming, DetectsBackwardJumpEvenWhenRosTimeStillIncreases) {
  const ClockSample before{100000000000LL, SteadyClock::time_point{}};
  const ClockSample after{101000000000LL, before.steady_time + 3s};

  EXPECT_TRUE(rosTimeDiscontinuous(before, after, kJumpToleranceSeconds));
}

TEST(InputTiming, ReceiptTimeoutsUseTheirOwnSteadyIntervals) {
  const auto received = SteadyClock::time_point{};

  EXPECT_NEAR(ageSeconds(received + 250ms, received), 0.25, 1.0e-12);
  EXPECT_GT(ageSeconds(received + 251ms, received), 0.25);
  EXPECT_NEAR(ageSeconds(received + 1500ms, received), 1.5, 1.0e-12);
  EXPECT_GT(ageSeconds(received + 1501ms, received), 1.5);
  EXPECT_NEAR(ageSeconds(received + 500ms, received), 0.5, 1.0e-12);
  EXPECT_GT(ageSeconds(received + 501ms, received), 0.5);
}

}  // namespace
