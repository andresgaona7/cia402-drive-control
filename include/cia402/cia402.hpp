// CiA 402 (IEC 61800-7-201) drive profile: control word, status word,
// device states and modes of operation.
//
// Everything here comes from the public CiA 402 profile. Bit positions and
// object indices are given in the comments so they can be checked against the
// standard or a drive manual.
#pragma once

#include <cstdint>
#include <string_view>

namespace cia402 {

// Object dictionary indices used by this project (for reference and for the
// process-image layout in process_image_io.hpp).
namespace od {
constexpr std::uint16_t kErrorCode = 0x603F;
constexpr std::uint16_t kControlword = 0x6040;
constexpr std::uint16_t kStatusword = 0x6041;
constexpr std::uint16_t kModesOfOperation = 0x6060;
constexpr std::uint16_t kModesOfOperationDisplay = 0x6061;
constexpr std::uint16_t kPositionActualValue = 0x6064;
constexpr std::uint16_t kFollowingErrorWindow = 0x6065;
constexpr std::uint16_t kVelocityActualValue = 0x606C;
constexpr std::uint16_t kTargetPosition = 0x607A;
constexpr std::uint16_t kMaxProfileVelocity = 0x607F;
constexpr std::uint16_t kProfileVelocity = 0x6081;
constexpr std::uint16_t kProfileAcceleration = 0x6083;
constexpr std::uint16_t kProfileDeceleration = 0x6084;
constexpr std::uint16_t kQuickStopDeceleration = 0x6085;
}  // namespace od

// Control word (0x6040) bits.
namespace cw {
constexpr std::uint16_t kSwitchOn = 1u << 0;
constexpr std::uint16_t kEnableVoltage = 1u << 1;
constexpr std::uint16_t kQuickStop = 1u << 2;  // active low: 0 = quick stop
constexpr std::uint16_t kEnableOperation = 1u << 3;
constexpr std::uint16_t kNewSetPoint = 1u << 4;           // PP mode
constexpr std::uint16_t kChangeSetImmediately = 1u << 5;  // PP mode
constexpr std::uint16_t kRelative = 1u << 6;              // PP mode
constexpr std::uint16_t kFaultReset = 1u << 7;            // acts on rising edge
constexpr std::uint16_t kHalt = 1u << 8;

// The low bits of the device-control commands.
constexpr std::uint16_t kCommandMask = 0x008F;
}  // namespace cw

// Status word (0x6041) bits.
namespace sw {
constexpr std::uint16_t kReadyToSwitchOn = 1u << 0;
constexpr std::uint16_t kSwitchedOn = 1u << 1;
constexpr std::uint16_t kOperationEnabled = 1u << 2;
constexpr std::uint16_t kFault = 1u << 3;
constexpr std::uint16_t kVoltageEnabled = 1u << 4;
constexpr std::uint16_t kQuickStop = 1u << 5;  // active low: 0 = quick stop active
constexpr std::uint16_t kSwitchOnDisabled = 1u << 6;
constexpr std::uint16_t kWarning = 1u << 7;
constexpr std::uint16_t kRemote = 1u << 9;
constexpr std::uint16_t kTargetReached = 1u << 10;
constexpr std::uint16_t kInternalLimitActive = 1u << 11;
// Bit 12 and 13 depend on the mode of operation.
constexpr std::uint16_t kSetPointAcknowledge = 1u << 12;  // PP
constexpr std::uint16_t kFollowsCommand = 1u << 12;       // CSP
constexpr std::uint16_t kFollowingError = 1u << 13;       // PP and CSP
}  // namespace sw

// The eight states of the CiA 402 power drive state machine.
enum class State : std::uint8_t {
  NotReadyToSwitchOn,
  SwitchOnDisabled,
  ReadyToSwitchOn,
  SwitchedOn,
  OperationEnabled,
  QuickStopActive,
  FaultReactionActive,
  Fault,
};

// Device-control commands, encoded in control word bits 0-3 and 7.
enum class Command : std::uint8_t {
  None,  // keep the current state
  Shutdown,
  SwitchOn,
  DisableVoltage,
  QuickStop,
  DisableOperation,
  EnableOperation,
  FaultReset,
};

// Modes of operation (0x6060). Only the two used here are listed; the drive
// rejects anything else.
enum class Mode : std::int8_t {
  None = 0,
  ProfilePosition = 1,            // PP
  CyclicSynchronousPosition = 8,  // CSP
};

// Decodes the device state from a status word (master side).
State decodeState(std::uint16_t statusword);

// The status-word bits that encode a state (drive side). Bits 0-3, 5 and 6;
// voltage-enabled (bit 4) is set in every state where power is applied.
std::uint16_t encodeState(State state);

// Control word bits for a command. FaultReset returns bit 7 only; the drive
// acts on its rising edge, so the master must send a 0 first.
std::uint16_t encodeCommand(Command command);

// Decodes the command a control word asks for (drive side). Fault reset is
// not reported here because it needs edge detection; see SimulatedDrive.
Command decodeCommand(std::uint16_t controlword);

// The state the drive moves to when it receives `command` in `from`, following
// the transitions numbered 2-12 and 15 in the CiA 402 state diagram. Returns
// `from` when the command is not valid in that state.
State nextState(State from, Command command);

// The command a master should send this cycle to move from `current` towards
// `target`. Only SwitchOnDisabled, ReadyToSwitchOn, SwitchedOn and
// OperationEnabled are valid targets. In Fault it returns None: clearing a
// fault needs an explicit reset (see Axis::resetFault).
Command commandTowards(State current, State target);

std::string_view toString(State state);
std::string_view toString(Command command);
std::string_view toString(Mode mode);

}  // namespace cia402
