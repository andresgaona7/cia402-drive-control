#include <gtest/gtest.h>

#include "cia402/cia402.hpp"

using namespace cia402;

namespace {
const State kAllStates[] = {
    State::NotReadyToSwitchOn, State::SwitchOnDisabled, State::ReadyToSwitchOn,
    State::SwitchedOn,         State::OperationEnabled, State::QuickStopActive,
    State::FaultReactionActive, State::Fault,
};
}  // namespace

TEST(StatusWord, DecodesTableValues) {
  // Typical status words as read from drives (with bit 9 "remote" and
  // mode-specific bits set where it makes sense).
  EXPECT_EQ(decodeState(0x0000), State::NotReadyToSwitchOn);
  EXPECT_EQ(decodeState(0x0250), State::SwitchOnDisabled);
  EXPECT_EQ(decodeState(0x0231), State::ReadyToSwitchOn);
  EXPECT_EQ(decodeState(0x0233), State::SwitchedOn);
  EXPECT_EQ(decodeState(0x1637), State::OperationEnabled);
  EXPECT_EQ(decodeState(0x0217), State::QuickStopActive);
  EXPECT_EQ(decodeState(0x021F), State::FaultReactionActive);
  EXPECT_EQ(decodeState(0x0218), State::Fault);
}

TEST(StatusWord, EncodeDecodeRoundTrip) {
  for (State s : kAllStates) {
    EXPECT_EQ(decodeState(encodeState(s)), s) << toString(s);
    // Unrelated bits must not change the decoded state.
    EXPECT_EQ(decodeState(encodeState(s) | sw::kRemote | sw::kTargetReached |
                          sw::kWarning | sw::kSetPointAcknowledge),
              s)
        << toString(s);
  }
}

TEST(ControlWord, CommandsRoundTrip) {
  EXPECT_EQ(decodeCommand(encodeCommand(Command::Shutdown)), Command::Shutdown);
  EXPECT_EQ(decodeCommand(encodeCommand(Command::SwitchOn)), Command::SwitchOn);
  EXPECT_EQ(decodeCommand(encodeCommand(Command::EnableOperation)), Command::EnableOperation);
  EXPECT_EQ(decodeCommand(encodeCommand(Command::DisableVoltage)), Command::DisableVoltage);
  EXPECT_EQ(decodeCommand(encodeCommand(Command::QuickStop)), Command::QuickStop);
}

TEST(ControlWord, DisableVoltageBeatsEverything) {
  // Bit 1 low means disable voltage whatever the other bits say.
  EXPECT_EQ(decodeCommand(0x000D), Command::DisableVoltage);
  // Bit 2 low (with bit 1 high) means quick stop.
  EXPECT_EQ(decodeCommand(0x000B), Command::QuickStop);
  // Bit 0 low means shutdown even with bit 3 set.
  EXPECT_EQ(decodeCommand(0x000E), Command::Shutdown);
  // Mode-specific bits do not change the command.
  EXPECT_EQ(decodeCommand(0x001F | cw::kHalt), Command::EnableOperation);
}

TEST(Transitions, EnableSequence) {
  State s = State::SwitchOnDisabled;
  s = nextState(s, Command::Shutdown);
  EXPECT_EQ(s, State::ReadyToSwitchOn);
  s = nextState(s, Command::SwitchOn);
  EXPECT_EQ(s, State::SwitchedOn);
  s = nextState(s, Command::EnableOperation);
  EXPECT_EQ(s, State::OperationEnabled);
}

TEST(Transitions, CannotSkipSteps) {
  EXPECT_EQ(nextState(State::SwitchOnDisabled, Command::SwitchOn), State::SwitchOnDisabled);
  EXPECT_EQ(nextState(State::SwitchOnDisabled, Command::EnableOperation),
            State::SwitchOnDisabled);
  EXPECT_EQ(nextState(State::Fault, Command::EnableOperation), State::Fault);
  EXPECT_EQ(nextState(State::Fault, Command::Shutdown), State::Fault);
}

TEST(Transitions, WayDownFromOperationEnabled) {
  EXPECT_EQ(nextState(State::OperationEnabled, Command::DisableOperation), State::SwitchedOn);
  EXPECT_EQ(nextState(State::OperationEnabled, Command::Shutdown), State::ReadyToSwitchOn);
  EXPECT_EQ(nextState(State::OperationEnabled, Command::DisableVoltage),
            State::SwitchOnDisabled);
  EXPECT_EQ(nextState(State::OperationEnabled, Command::QuickStop), State::QuickStopActive);
  EXPECT_EQ(nextState(State::QuickStopActive, Command::DisableVoltage),
            State::SwitchOnDisabled);
  EXPECT_EQ(nextState(State::Fault, Command::FaultReset), State::SwitchOnDisabled);
}

TEST(Master, CommandTowardsWalksTheStateMachine) {
  // Feeding the master's command back through the drive's transitions must
  // reach the target in a few steps from any non-fault state.
  const State starts[] = {State::SwitchOnDisabled, State::ReadyToSwitchOn,
                          State::SwitchedOn, State::OperationEnabled};
  const State targets[] = {State::SwitchOnDisabled, State::ReadyToSwitchOn,
                           State::SwitchedOn, State::OperationEnabled};
  for (State start : starts) {
    for (State target : targets) {
      State s = start;
      for (int i = 0; i < 4 && s != target; ++i) {
        s = nextState(s, decodeCommand(encodeCommand(commandTowards(s, target))));
      }
      EXPECT_EQ(s, target) << toString(start) << " -> " << toString(target);
    }
  }
}

TEST(Master, NoCommandInFault) {
  EXPECT_EQ(commandTowards(State::Fault, State::OperationEnabled), Command::None);
}
