#include "cia402/cia402.hpp"

namespace cia402 {

State decodeState(std::uint16_t s) {
  // Masks and values from the CiA 402 status word table.
  if ((s & 0x004F) == 0x0000) return State::NotReadyToSwitchOn;
  if ((s & 0x004F) == 0x0040) return State::SwitchOnDisabled;
  if ((s & 0x006F) == 0x0021) return State::ReadyToSwitchOn;
  if ((s & 0x006F) == 0x0023) return State::SwitchedOn;
  if ((s & 0x006F) == 0x0027) return State::OperationEnabled;
  if ((s & 0x006F) == 0x0007) return State::QuickStopActive;
  if ((s & 0x004F) == 0x000F) return State::FaultReactionActive;
  if ((s & 0x004F) == 0x0008) return State::Fault;
  // Bit patterns the table does not define: treat as not ready.
  return State::NotReadyToSwitchOn;
}

std::uint16_t encodeState(State state) {
  using namespace sw;
  switch (state) {
    case State::NotReadyToSwitchOn:
      return 0;
    case State::SwitchOnDisabled:
      return kSwitchOnDisabled;
    case State::ReadyToSwitchOn:
      return kQuickStop | kReadyToSwitchOn | kVoltageEnabled;
    case State::SwitchedOn:
      return kQuickStop | kReadyToSwitchOn | kSwitchedOn | kVoltageEnabled;
    case State::OperationEnabled:
      return kQuickStop | kReadyToSwitchOn | kSwitchedOn | kOperationEnabled |
             kVoltageEnabled;
    case State::QuickStopActive:
      return kReadyToSwitchOn | kSwitchedOn | kOperationEnabled |
             kVoltageEnabled;
    case State::FaultReactionActive:
      return kReadyToSwitchOn | kSwitchedOn | kOperationEnabled | kFault |
             kVoltageEnabled;
    case State::Fault:
      return kFault;
  }
  return 0;
}

std::uint16_t encodeCommand(Command command) {
  switch (command) {
    case Command::None:
      return 0x0000;
    case Command::Shutdown:
      return 0x0006;
    case Command::SwitchOn:
    case Command::DisableOperation:
      return 0x0007;
    case Command::DisableVoltage:
      return 0x0000;
    case Command::QuickStop:
      return 0x0002;
    case Command::EnableOperation:
      return 0x000F;
    case Command::FaultReset:
      return cw::kFaultReset;
  }
  return 0x0000;
}

Command decodeCommand(std::uint16_t c) {
  // Priority follows the standard's command table: disable voltage beats
  // quick stop, which beats the rest.
  if ((c & cw::kEnableVoltage) == 0) return Command::DisableVoltage;
  if ((c & cw::kQuickStop) == 0) return Command::QuickStop;
  if ((c & cw::kSwitchOn) == 0) return Command::Shutdown;
  if ((c & cw::kEnableOperation) == 0) return Command::SwitchOn;  // or DisableOperation
  return Command::EnableOperation;
}

State nextState(State from, Command command) {
  switch (from) {
    case State::SwitchOnDisabled:
      if (command == Command::Shutdown) return State::ReadyToSwitchOn;  // 2
      break;
    case State::ReadyToSwitchOn:
      if (command == Command::SwitchOn || command == Command::DisableOperation)
        return State::SwitchedOn;  // 3
      if (command == Command::EnableOperation)
        return State::SwitchedOn;  // 3, many drives also allow 3+4 at once
      if (command == Command::DisableVoltage || command == Command::QuickStop)
        return State::SwitchOnDisabled;  // 7
      break;
    case State::SwitchedOn:
      if (command == Command::EnableOperation) return State::OperationEnabled;  // 4
      if (command == Command::Shutdown) return State::ReadyToSwitchOn;  // 6
      if (command == Command::DisableVoltage || command == Command::QuickStop)
        return State::SwitchOnDisabled;  // 10
      break;
    case State::OperationEnabled:
      if (command == Command::DisableOperation || command == Command::SwitchOn)
        return State::SwitchedOn;  // 5
      if (command == Command::Shutdown) return State::ReadyToSwitchOn;  // 8
      if (command == Command::DisableVoltage) return State::SwitchOnDisabled;  // 9
      if (command == Command::QuickStop) return State::QuickStopActive;  // 11
      break;
    case State::QuickStopActive:
      if (command == Command::DisableVoltage) return State::SwitchOnDisabled;  // 12
      break;
    case State::Fault:
      if (command == Command::FaultReset) return State::SwitchOnDisabled;  // 15
      break;
    case State::NotReadyToSwitchOn:
    case State::FaultReactionActive:
      // Left automatically by the drive (transitions 1 and 14).
      break;
  }
  return from;
}

Command commandTowards(State current, State target) {
  const bool wantEnabled = target == State::OperationEnabled;
  const bool wantSwitchedOn = wantEnabled || target == State::SwitchedOn;
  const bool wantReady = wantSwitchedOn || target == State::ReadyToSwitchOn;

  switch (current) {
    case State::SwitchOnDisabled:
      return wantReady ? Command::Shutdown : Command::DisableVoltage;
    case State::ReadyToSwitchOn:
      return wantSwitchedOn ? Command::SwitchOn : wantReady ? Command::Shutdown
                                                            : Command::DisableVoltage;
    case State::SwitchedOn:
      if (wantEnabled) return Command::EnableOperation;
      if (wantSwitchedOn) return Command::SwitchOn;
      return wantReady ? Command::Shutdown : Command::DisableVoltage;
    case State::OperationEnabled:
      if (wantEnabled) return Command::EnableOperation;
      if (wantSwitchedOn) return Command::DisableOperation;
      return wantReady ? Command::Shutdown : Command::DisableVoltage;
    case State::QuickStopActive:
      // Keep the quick stop command; the drive ends in SwitchOnDisabled.
      return Command::QuickStop;
    case State::NotReadyToSwitchOn:
    case State::FaultReactionActive:
    case State::Fault:
      return Command::None;
  }
  return Command::None;
}

std::string_view toString(State state) {
  switch (state) {
    case State::NotReadyToSwitchOn: return "Not ready to switch on";
    case State::SwitchOnDisabled: return "Switch on disabled";
    case State::ReadyToSwitchOn: return "Ready to switch on";
    case State::SwitchedOn: return "Switched on";
    case State::OperationEnabled: return "Operation enabled";
    case State::QuickStopActive: return "Quick stop active";
    case State::FaultReactionActive: return "Fault reaction active";
    case State::Fault: return "Fault";
  }
  return "?";
}

std::string_view toString(Command command) {
  switch (command) {
    case Command::None: return "None";
    case Command::Shutdown: return "Shutdown";
    case Command::SwitchOn: return "Switch on";
    case Command::DisableVoltage: return "Disable voltage";
    case Command::QuickStop: return "Quick stop";
    case Command::DisableOperation: return "Disable operation";
    case Command::EnableOperation: return "Enable operation";
    case Command::FaultReset: return "Fault reset";
  }
  return "?";
}

std::string_view toString(Mode mode) {
  switch (mode) {
    case Mode::None: return "None";
    case Mode::ProfilePosition: return "PP";
    case Mode::CyclicSynchronousPosition: return "CSP";
  }
  return "?";
}

}  // namespace cia402
