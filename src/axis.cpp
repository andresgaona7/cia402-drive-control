#include "cia402/axis.hpp"

namespace cia402 {

void Axis::enable() { request_ = Request::Enabled; }

void Axis::disable() {
  request_ = Request::Disabled;
  movePending_ = false;
}

void Axis::quickStop() {
  request_ = Request::QuickStop;
  movePending_ = false;
}

void Axis::resetFault() { resetRequested_ = true; }

void Axis::setMode(Mode mode) {
  if (mode != mode_) movePending_ = false;
  mode_ = mode;
}

bool Axis::moveTo(const ProfileMove& move) {
  if (!isEnabled() || mode_ != Mode::ProfilePosition ||
      modeDisplay() != Mode::ProfilePosition) {
    return false;
  }
  // The drive has not finished the previous handshake yet.
  if (movePending_ || (inputs_.statusword & sw::kSetPointAcknowledge)) return false;
  pendingMove_ = move;
  movePending_ = true;
  return true;
}

void Axis::halt(bool on) { halt_ = on; }

bool Axis::moveDone() const {
  // While halted, bit 10 means "stopped", not "arrived"; also ignore it for
  // inputs the drive produced before the halt was released.
  return !halt_ && !haltInInputs_ && !movePending_ &&
         (inputs_.statusword & sw::kSetPointAcknowledge) == 0 &&
         (inputs_.statusword & sw::kTargetReached) != 0;
}

void Axis::update() {
  inputs_ = io_.read();
  haltInInputs_ = haltWritten_;
  const bool hadFault = hasFault();
  state_ = decodeState(inputs_.statusword);

  // A fault always drops the enable request: the axis never re-enables by
  // itself after a fault has been reset.
  if (hasFault() && !hadFault) {
    request_ = Request::Disabled;
    movePending_ = false;
  }

  std::uint16_t c = 0;
  if (state_ == State::Fault) {
    // Fault reset acts on a rising edge of bit 7: alternate 0 and 1 until
    // the drive leaves Fault (it stays there while the cause is present).
    if (resetRequested_) {
      if (resetEdgeHigh_) c = encodeCommand(Command::FaultReset);
      resetEdgeHigh_ = !resetEdgeHigh_;
    }
  } else {
    if (state_ != State::FaultReactionActive) {
      resetRequested_ = false;
      resetEdgeHigh_ = false;
    }
    if (request_ == Request::QuickStop && state_ == State::SwitchOnDisabled) {
      request_ = Request::Disabled;
    }

    Command command = Command::None;
    switch (request_) {
      case Request::Enabled:
        command = commandTowards(state_, State::OperationEnabled);
        break;
      case Request::Disabled:
        command = commandTowards(state_, State::SwitchOnDisabled);
        break;
      case Request::QuickStop:
        command = (state_ == State::OperationEnabled || state_ == State::QuickStopActive)
                      ? Command::QuickStop
                      : commandTowards(state_, State::SwitchOnDisabled);
        break;
    }
    c = encodeCommand(command);
  }

  outputs_.modeOfOperation = static_cast<std::int8_t>(mode_);

  // Until the drive is enabled, a CSP target equal to the actual position
  // makes enabling bumpless.
  if (state_ != State::OperationEnabled) cspTarget_ = inputs_.positionActual;

  if (mode_ == Mode::CyclicSynchronousPosition) {
    outputs_.targetPosition = cspTarget_;
  } else if (mode_ == Mode::ProfilePosition) {
    // Set-point handshake: hold bit 4 high until the drive acknowledges with
    // status bit 12, then drop it so the drive can take the next one.
    if (movePending_ && (inputs_.statusword & sw::kSetPointAcknowledge)) {
      movePending_ = false;
    }
    if (state_ != State::OperationEnabled) movePending_ = false;

    if (movePending_) {
      outputs_.targetPosition = pendingMove_.target;
      outputs_.profileVelocity = pendingMove_.velocity;
      outputs_.profileAcceleration = pendingMove_.acceleration;
      outputs_.profileDeceleration = pendingMove_.deceleration;
      c |= cw::kNewSetPoint;
      if (pendingMove_.changeImmediately) c |= cw::kChangeSetImmediately;
      if (pendingMove_.relative) c |= cw::kRelative;
    }
    if (halt_ && state_ == State::OperationEnabled) c |= cw::kHalt;
  }

  outputs_.controlword = c;
  haltWritten_ = (c & cw::kHalt) != 0;
  io_.write(outputs_);
}

}  // namespace cia402
