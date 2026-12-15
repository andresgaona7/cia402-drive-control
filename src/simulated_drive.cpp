#include "cia402/simulated_drive.hpp"

#include <algorithm>
#include <cmath>

namespace cia402 {
namespace {

double clampAbs(double value, double limit) {
  return std::clamp(value, -limit, limit);
}

}  // namespace

SimulatedDrive::SimulatedDrive(SimulatedDriveConfig config)
    : config_(config), position_(config.initialPosition), ppTarget_(config.initialPosition) {
  publish();
}

void SimulatedDrive::injectFault(std::uint16_t errorCode, bool latched) {
  pendingFault_ = errorCode;
  latchedFault_ = latched;
}

void SimulatedDrive::raiseFault(std::uint16_t errorCode) {
  if (state_ == State::Fault || state_ == State::FaultReactionActive) return;
  errorCode_ = errorCode;
  state_ = State::FaultReactionActive;  // transition 13
}

void SimulatedDrive::runStateMachine() {
  const std::uint16_t c = outputs_.controlword;
  const bool resetEdge =
      (c & cw::kFaultReset) != 0 && (previousControlword_ & cw::kFaultReset) == 0;
  previousControlword_ = c;

  switch (state_) {
    case State::NotReadyToSwitchOn:
      if (++initCount_ >= config_.initCycles) state_ = State::SwitchOnDisabled;  // 1
      break;
    case State::FaultReactionActive:
      // The fault reaction here is "stop at once"; real drives may brake first.
      velocity_ = 0.0;
      state_ = State::Fault;  // 14
      break;
    case State::Fault:
      if (resetEdge && !latchedFault_) {
        state_ = State::SwitchOnDisabled;  // 15
        errorCode_ = 0;
        followingError_ = false;
      }
      break;
    default: {
      const State before = state_;
      state_ = nextState(state_, decodeCommand(c));
      if (state_ == State::OperationEnabled && before != State::OperationEnabled) {
        // Start from rest at the current position.
        ppTarget_ = position_;
        targetReached_ = true;
      }
      break;
    }
  }

  if (pendingFault_ != 0) {
    raiseFault(pendingFault_);
    pendingFault_ = 0;
  }
}

void SimulatedDrive::decelerate(double deceleration, double dt) {
  const double dv = deceleration * dt;
  if (std::abs(velocity_) <= dv) {
    velocity_ = 0.0;
  } else {
    velocity_ -= std::copysign(dv, velocity_);
  }
  position_ += velocity_ * dt;
}

void SimulatedDrive::runProfilePosition(double dt) {
  const std::uint16_t c = outputs_.controlword;
  const bool newSetPoint = (c & cw::kNewSetPoint) != 0;
  const bool halt = (c & cw::kHalt) != 0;

  // Set-point handshake: accept on bit 4 high, acknowledge with status bit
  // 12, and release the acknowledge when the master drops bit 4.
  if (newSetPoint && !setPointAcknowledge_) {
    const double target = static_cast<double>(outputs_.targetPosition);
    // This drive does not buffer set-points: a new one always replaces the
    // move in progress, whatever bit 5 says.
    ppTarget_ = (c & cw::kRelative) ? ppTarget_ + target : target;
    ppVelocity_ = std::min<double>(outputs_.profileVelocity, config_.maxVelocity);
    if (ppVelocity_ <= 0.0) ppVelocity_ = config_.maxVelocity;
    ppAcceleration_ = outputs_.profileAcceleration > 0 ? outputs_.profileAcceleration
                                                       : config_.quickStopDeceleration;
    ppDeceleration_ = outputs_.profileDeceleration > 0 ? outputs_.profileDeceleration
                                                       : config_.quickStopDeceleration;
    setPointAcknowledge_ = true;
    targetReached_ = false;
  } else if (!newSetPoint) {
    setPointAcknowledge_ = false;
  }

  // Online trapezoidal profile: the speed is limited by the profile velocity
  // and by the speed from which the drive can still stop at the target.
  const double distance = ppTarget_ - position_;
  double desired = 0.0;
  if (!halt) {
    desired = std::copysign(
        std::min(ppVelocity_, std::sqrt(2.0 * ppDeceleration_ * std::abs(distance))),
        distance);
  }
  const bool slowingDown =
      std::abs(desired) < std::abs(velocity_) || desired * velocity_ < 0.0;
  const double rate = slowingDown ? ppDeceleration_ : ppAcceleration_;
  velocity_ += clampAbs(desired - velocity_, rate * dt);
  position_ += velocity_ * dt;

  if (halt) {
    targetReached_ = velocity_ == 0.0;  // bit 10 means "halted" while halt is set
    return;
  }

  // Snap onto the target once the remaining distance fits in one step at a
  // speed the drive could stop from in one step.
  const double remaining = ppTarget_ - position_;
  const bool crossed = remaining * distance < 0.0;
  if ((crossed || std::abs(remaining) <= std::abs(velocity_) * dt) &&
      std::abs(velocity_) <= 2.0 * ppDeceleration_ * dt) {
    position_ = ppTarget_;
    velocity_ = 0.0;
  }
  targetReached_ = velocity_ == 0.0 &&
                   std::abs(ppTarget_ - position_) <= config_.positionWindow;
}

void SimulatedDrive::runCyclicSynchronousPosition(double dt) {
  // The master interpolates; the drive follows the target every cycle,
  // limited by its maximum velocity.
  const double target = static_cast<double>(outputs_.targetPosition);
  const double step = clampAbs(target - position_, config_.maxVelocity * dt);
  velocity_ = step / dt;
  position_ += step;

  followingError_ = std::abs(target - position_) > config_.followingErrorWindow;
  if (followingError_) raiseFault(error::kFollowingError);
}

void SimulatedDrive::step(double dt) {
  runStateMachine();

  // Mode of operation: only PP and CSP are supported.
  const auto requested = static_cast<Mode>(outputs_.modeOfOperation);
  if (requested == Mode::ProfilePosition ||
      requested == Mode::CyclicSynchronousPosition) {
    if (requested != mode_) {
      ppTarget_ = position_;
      targetReached_ = true;
      setPointAcknowledge_ = false;
    }
    mode_ = requested;
  }

  switch (state_) {
    case State::OperationEnabled:
      if (mode_ == Mode::ProfilePosition) {
        runProfilePosition(dt);
      } else if (mode_ == Mode::CyclicSynchronousPosition) {
        runCyclicSynchronousPosition(dt);
      }
      break;
    case State::QuickStopActive:
      decelerate(config_.quickStopDeceleration, dt);
      // Quick stop option code 2: stop, then go to Switch on disabled.
      if (velocity_ == 0.0) state_ = State::SwitchOnDisabled;  // 12
      break;
    default:
      // Power stage off (or fault): this ideal motor simply stops.
      velocity_ = 0.0;
      ppTarget_ = position_;
      setPointAcknowledge_ = false;
      break;
  }

  publish();
}

void SimulatedDrive::publish() {
  std::uint16_t s = encodeState(state_) | sw::kRemote;
  if (state_ == State::OperationEnabled) {
    if (mode_ == Mode::ProfilePosition) {
      if (targetReached_) s |= sw::kTargetReached;
      if (setPointAcknowledge_) s |= sw::kSetPointAcknowledge;
    } else if (mode_ == Mode::CyclicSynchronousPosition) {
      s |= sw::kFollowsCommand;
    }
  }
  if (followingError_) s |= sw::kFollowingError;

  inputs_.statusword = s;
  inputs_.modeDisplay = static_cast<std::int8_t>(mode_);
  inputs_.positionActual = static_cast<std::int32_t>(std::llround(position_));
  inputs_.velocityActual = static_cast<std::int32_t>(std::llround(velocity_));
  inputs_.errorCode = errorCode_;
}

}  // namespace cia402
