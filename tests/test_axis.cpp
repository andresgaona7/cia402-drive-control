// Master (Axis) against the simulated drive, cycle by cycle.

#include <gtest/gtest.h>

#include <cstdlib>
#include <functional>

#include "cia402/axis.hpp"
#include "cia402/simulated_drive.hpp"

using namespace cia402;

namespace {

constexpr double kDt = 0.001;

struct Bench {
  explicit Bench(SimulatedDriveConfig config = {}) : drive(config), axis(drive) {}

  void tick() {
    axis.update();
    drive.step(kDt);
  }

  // Returns the number of cycles it took, or -1 if `done` never became true.
  int runUntil(const std::function<bool()>& done, int limit = 20'000) {
    for (int i = 1; i <= limit; ++i) {
      tick();
      if (done()) return i;
    }
    return -1;
  }

  void enable(Mode mode) {
    axis.setMode(mode);
    axis.enable();
    ASSERT_GT(runUntil([&] { return axis.isEnabled() && axis.modeDisplay() == mode; }), 0);
  }

  SimulatedDrive drive;
  Axis axis;
};

ProfileMove move(std::int32_t target) {
  return {target, 100'000, 1'000'000, 1'000'000};
}

}  // namespace

TEST(Axis, EnableGoesThroughEveryState) {
  Bench b;
  b.axis.enable();
  std::vector<State> seen;
  for (int i = 0; i < 20; ++i) {
    b.tick();
    if (seen.empty() || seen.back() != b.drive.state()) seen.push_back(b.drive.state());
  }
  const std::vector<State> expected{State::NotReadyToSwitchOn, State::SwitchOnDisabled,
                                    State::ReadyToSwitchOn, State::SwitchedOn,
                                    State::OperationEnabled};
  EXPECT_EQ(seen, expected);
}

TEST(Axis, DisableTurnsPowerOff) {
  Bench b;
  b.enable(Mode::CyclicSynchronousPosition);
  b.axis.disable();
  EXPECT_GT(b.runUntil([&] { return b.axis.state() == State::SwitchOnDisabled; }), 0);
}

TEST(ProfilePosition, MoveReachesTarget) {
  Bench b;
  b.enable(Mode::ProfilePosition);
  ASSERT_TRUE(b.axis.moveTo(move(50'000)));
  b.tick();
  EXPECT_FALSE(b.axis.moveDone());
  ASSERT_GT(b.runUntil([&] { return b.axis.moveDone(); }), 0);
  EXPECT_EQ(b.axis.position(), 50'000);
  EXPECT_EQ(b.axis.velocity(), 0);
}

TEST(ProfilePosition, MoveTimeMatchesTrapezoid) {
  // 100'000 counts at 100'000 c/s with 1e6 c/s^2: 0.1 s ramp up, 0.9 s
  // cruise, 0.1 s ramp down = 1.1 s.
  Bench b;
  b.enable(Mode::ProfilePosition);
  ASSERT_TRUE(b.axis.moveTo(move(100'000)));
  b.tick();
  const int cycles = b.runUntil([&] { return b.axis.moveDone(); });
  EXPECT_NEAR(cycles * kDt, 1.1, 0.02);
}

TEST(ProfilePosition, PeakVelocityRespectsProfile) {
  Bench b;
  b.enable(Mode::ProfilePosition);
  ASSERT_TRUE(b.axis.moveTo(move(-80'000)));
  int peak = 0;
  b.tick();
  b.runUntil([&] {
    peak = std::max(peak, std::abs(b.axis.velocity()));
    return b.axis.moveDone();
  });
  EXPECT_LE(peak, 100'000);
  EXPECT_GE(peak, 99'000);
}

TEST(ProfilePosition, SetPointHandshake) {
  Bench b;
  b.enable(Mode::ProfilePosition);
  ASSERT_TRUE(b.axis.moveTo(move(10'000)));
  // A second set-point is refused until the first one is acknowledged.
  EXPECT_FALSE(b.axis.moveTo(move(20'000)));

  b.axis.update();  // master raises bit 4
  EXPECT_TRUE(b.axis.outputs().controlword & cw::kNewSetPoint);
  b.drive.step(kDt);  // drive acknowledges
  EXPECT_TRUE(b.drive.read().statusword & sw::kSetPointAcknowledge);

  b.axis.update();  // master sees bit 12 and drops bit 4
  EXPECT_FALSE(b.axis.outputs().controlword & cw::kNewSetPoint);
  b.drive.step(kDt);  // drive releases bit 12
  EXPECT_FALSE(b.drive.read().statusword & sw::kSetPointAcknowledge);

  b.axis.update();
  EXPECT_TRUE(b.axis.moveTo(move(20'000)));  // now accepted
}

TEST(ProfilePosition, NewSetPointReplacesMoveInProgress) {
  Bench b;
  b.enable(Mode::ProfilePosition);
  ASSERT_TRUE(b.axis.moveTo(move(100'000)));
  b.runUntil([&] { return b.axis.position() > 20'000; });
  ASSERT_GT(b.runUntil([&] { return b.axis.moveTo(move(-10'000)); }), 0);
  b.tick();
  ASSERT_GT(b.runUntil([&] { return b.axis.moveDone(); }), 0);
  EXPECT_EQ(b.axis.position(), -10'000);
}

TEST(ProfilePosition, RefusedWhenDisabledOrInCsp) {
  Bench b;
  b.tick();
  EXPECT_FALSE(b.axis.moveTo(move(1'000)));
  b.enable(Mode::CyclicSynchronousPosition);
  EXPECT_FALSE(b.axis.moveTo(move(1'000)));
}

TEST(ProfilePosition, HaltStopsAndHolds) {
  Bench b;
  b.enable(Mode::ProfilePosition);
  ASSERT_TRUE(b.axis.moveTo(move(100'000)));
  b.runUntil([&] { return b.axis.position() > 30'000; });
  b.axis.halt(true);
  ASSERT_GT(b.runUntil([&] { return b.axis.velocity() == 0; }), 0);
  const auto stoppedAt = b.axis.position();
  EXPECT_LT(stoppedAt, 100'000);
  for (int i = 0; i < 100; ++i) b.tick();
  EXPECT_EQ(b.axis.position(), stoppedAt);
  b.axis.halt(false);
  ASSERT_GT(b.runUntil([&] { return b.axis.moveDone(); }), 0);
  EXPECT_EQ(b.axis.position(), 100'000);
}

TEST(CyclicSynchronousPosition, EnableIsBumpless) {
  SimulatedDriveConfig config;
  config.initialPosition = 12'345;
  Bench b(config);
  b.enable(Mode::CyclicSynchronousPosition);
  for (int i = 0; i < 10; ++i) b.tick();
  EXPECT_EQ(b.axis.position(), 12'345);
  EXPECT_EQ(b.axis.cspTarget(), 12'345);
}

TEST(CyclicSynchronousPosition, FollowsTarget) {
  Bench b;
  b.enable(Mode::CyclicSynchronousPosition);
  for (int i = 1; i <= 500; ++i) {
    b.axis.setCspTarget(i * 100);  // 100'000 counts/s
    b.tick();
    EXPECT_EQ(b.axis.outputs().targetPosition, i * 100);
    ASSERT_EQ(b.drive.read().positionActual, i * 100);
  }
  EXPECT_TRUE(b.drive.read().statusword & sw::kFollowsCommand);
}

TEST(CyclicSynchronousPosition, JumpCausesFollowingErrorFault) {
  Bench b;
  b.enable(Mode::CyclicSynchronousPosition);
  b.axis.setCspTarget(1'000'000);  // far beyond one cycle at max velocity
  ASSERT_GT(b.runUntil([&] { return b.axis.hasFault(); }), 0);
  EXPECT_EQ(b.axis.errorCode(), error::kFollowingError);
  b.tick();
  EXPECT_EQ(b.axis.state(), State::Fault);
  EXPECT_TRUE(b.drive.read().statusword & sw::kFollowingError);
}

TEST(Faults, ResetNeedsARisingEdge) {
  Bench b;
  b.enable(Mode::ProfilePosition);
  b.drive.injectFault(error::kOvercurrent);
  ASSERT_GT(b.runUntil([&] { return b.axis.state() == State::Fault; }), 0);
  EXPECT_EQ(b.axis.errorCode(), error::kOvercurrent);

  // Without a reset request the drive stays in Fault.
  for (int i = 0; i < 50; ++i) b.tick();
  EXPECT_EQ(b.axis.state(), State::Fault);

  b.axis.resetFault();
  b.axis.update();
  EXPECT_FALSE(b.axis.outputs().controlword & cw::kFaultReset);  // low first
  b.drive.step(kDt);
  b.axis.update();
  EXPECT_TRUE(b.axis.outputs().controlword & cw::kFaultReset);  // then the edge
  b.drive.step(kDt);
  EXPECT_EQ(b.drive.state(), State::SwitchOnDisabled);
  EXPECT_EQ(b.drive.read().errorCode, 0);
}

TEST(Faults, NoAutomaticReenable) {
  Bench b;
  b.enable(Mode::CyclicSynchronousPosition);
  b.drive.injectFault(error::kDcLinkOvervoltage);
  ASSERT_GT(b.runUntil([&] { return b.axis.hasFault(); }), 0);
  b.axis.resetFault();
  ASSERT_GT(b.runUntil([&] { return b.axis.state() == State::SwitchOnDisabled; }), 0);
  for (int i = 0; i < 50; ++i) b.tick();
  EXPECT_EQ(b.axis.state(), State::SwitchOnDisabled);
  b.axis.enable();
  EXPECT_GT(b.runUntil([&] { return b.axis.isEnabled(); }), 0);
}

TEST(Faults, LatchedFaultSurvivesResetUntilCleared) {
  Bench b;
  b.enable(Mode::ProfilePosition);
  b.drive.injectFault(error::kOvercurrent, /*latched=*/true);
  ASSERT_GT(b.runUntil([&] { return b.axis.state() == State::Fault; }), 0);
  b.axis.resetFault();
  for (int i = 0; i < 50; ++i) b.tick();
  EXPECT_EQ(b.axis.state(), State::Fault);
  b.drive.clearFaultCause();
  EXPECT_GT(b.runUntil([&] { return b.axis.state() == State::SwitchOnDisabled; }), 0);
}

TEST(QuickStop, DeceleratesThenDisables) {
  SimulatedDriveConfig config;
  config.quickStopDeceleration = 2'000'000;
  Bench b(config);
  b.enable(Mode::ProfilePosition);
  ASSERT_TRUE(b.axis.moveTo(move(1'000'000)));
  b.runUntil([&] { return b.axis.velocity() >= 100'000; });

  b.axis.quickStop();
  b.tick();
  EXPECT_EQ(b.drive.state(), State::QuickStopActive);
  EXPECT_FALSE(b.drive.read().statusword & sw::kQuickStop);  // active low
  const int cycles = b.runUntil([&] { return b.axis.state() == State::SwitchOnDisabled; });
  // 100'000 c/s at 2e6 c/s^2 takes 50 ms.
  EXPECT_NEAR(cycles, 50, 3);
  EXPECT_EQ(b.axis.velocity(), 0);
}
