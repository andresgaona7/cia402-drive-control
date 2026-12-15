// Master-side control of one CiA 402 drive.
//
// Call update() exactly once per bus cycle. It reads the drive's inputs,
// works out the control word for the requested state and mode, and writes
// the outputs. Requests such as enable() or moveTo() only change what
// update() will send; nothing is written to the drive outside update().
#pragma once

#include <cstdint>

#include "cia402/cia402.hpp"
#include "cia402/drive_io.hpp"

namespace cia402 {

struct ProfileMove {
  std::int32_t target = 0;        // counts (absolute unless `relative`)
  std::uint32_t velocity = 0;     // counts/s
  std::uint32_t acceleration = 0; // counts/s^2
  std::uint32_t deceleration = 0; // counts/s^2
  bool relative = false;
  bool changeImmediately = true;  // replace a move in progress
};

class Axis {
 public:
  explicit Axis(IDriveIo& io) : io_(io) {}

  // --- requests (take effect on the next update) ---------------------------
  void enable();     // go to Operation enabled
  void disable();    // go to Switch on disabled (power off)
  void quickStop();  // stop with the drive's quick-stop deceleration
  void resetFault(); // send a fault reset edge; the axis stays disabled after
  void setMode(Mode mode);

  // PP: queue a move. Returns false if the axis is not in PP and enabled, or
  // if the previous set-point has not been acknowledged yet.
  bool moveTo(const ProfileMove& move);
  void halt(bool on);  // PP: decelerate and hold while set

  // CSP: the position the drive must be at in the next cycle. While the axis
  // is not enabled the target follows the actual position, so enabling never
  // makes the drive jump.
  void setCspTarget(std::int32_t position) { cspTarget_ = position; }

  // --- cyclic --------------------------------------------------------------
  void update();

  // --- status, from the last update ----------------------------------------
  State state() const { return state_; }
  Mode modeDisplay() const { return static_cast<Mode>(inputs_.modeDisplay); }
  bool isEnabled() const { return state_ == State::OperationEnabled; }
  bool hasFault() const {
    return state_ == State::Fault || state_ == State::FaultReactionActive;
  }
  std::uint16_t errorCode() const { return inputs_.errorCode; }
  std::int32_t position() const { return inputs_.positionActual; }
  std::int32_t velocity() const { return inputs_.velocityActual; }
  std::int32_t cspTarget() const { return cspTarget_; }
  // PP: the last queued move has been accepted and finished.
  bool moveDone() const;
  const DriveInputs& inputs() const { return inputs_; }
  const DriveOutputs& outputs() const { return outputs_; }

 private:
  enum class Request { Disabled, Enabled, QuickStop };

  IDriveIo& io_;
  DriveInputs inputs_{};
  DriveOutputs outputs_{};
  State state_ = State::NotReadyToSwitchOn;
  Request request_ = Request::Disabled;
  Mode mode_ = Mode::CyclicSynchronousPosition;

  bool resetRequested_ = false;
  bool resetEdgeHigh_ = false;

  // PP set-point handshake.
  ProfileMove pendingMove_{};
  bool movePending_ = false;   // bit 4 is (or is about to be) high
  bool halt_ = false;
  bool haltWritten_ = false;  // halt bit in the last control word written
  bool haltInInputs_ = false; // halt bit the current inputs were produced with

  std::int32_t cspTarget_ = 0;
};

}  // namespace cia402
