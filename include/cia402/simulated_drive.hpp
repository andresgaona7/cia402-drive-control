// A software drive that answers the master like a CiA 402 servo drive would:
// it runs the device state machine, supports PP and CSP, reports faults and
// moves an ideal (inertia-free) motor. It stands in for real hardware so the
// master-side code can be run and tested anywhere.
//
// It is not a model of any particular drive. Timing details that vary between
// vendors (how long the fault reaction lasts, whether PP set-points are
// buffered) are kept as simple as the standard allows.
#pragma once

#include <cstdint>

#include "cia402/cia402.hpp"
#include "cia402/drive_io.hpp"

namespace cia402 {

struct SimulatedDriveConfig {
  double maxVelocity = 500'000.0;               // 0x607F, counts/s
  double quickStopDeceleration = 5'000'000.0;   // 0x6085, counts/s^2
  std::uint32_t followingErrorWindow = 2'000;   // 0x6065, counts
  std::uint32_t positionWindow = 2;             // target-reached window, counts
  int initCycles = 2;                           // cycles spent in Not ready
  double initialPosition = 0.0;                 // counts
};

// Error codes (0x603F) this simulator can raise. Values follow the CiA 402
// error code list.
namespace error {
constexpr std::uint16_t kFollowingError = 0x8611;
constexpr std::uint16_t kOvercurrent = 0x2310;
constexpr std::uint16_t kDcLinkOvervoltage = 0x3210;
}  // namespace error

class SimulatedDrive : public IDriveIo {
 public:
  SimulatedDrive() : SimulatedDrive(SimulatedDriveConfig{}) {}
  explicit SimulatedDrive(SimulatedDriveConfig config);

  // IDriveIo: what the master sees on the bus.
  DriveInputs read() const override { return inputs_; }
  void write(const DriveOutputs& outputs) override { outputs_ = outputs; }

  // One bus cycle: take the last outputs, advance the drive by `dt` seconds,
  // and publish new inputs.
  void step(double dt);

  // Raise a fault on the next step. A `latched` fault cannot be reset until
  // clearFaultCause() is called, like a hardware fault that is still present.
  void injectFault(std::uint16_t errorCode, bool latched = false);
  void clearFaultCause() { latchedFault_ = false; }

  State state() const { return state_; }
  double position() const { return position_; }
  double velocity() const { return velocity_; }

 private:
  void runStateMachine();
  void runProfilePosition(double dt);
  void runCyclicSynchronousPosition(double dt);
  void decelerate(double deceleration, double dt);
  void publish();
  void raiseFault(std::uint16_t errorCode);

  SimulatedDriveConfig config_;
  DriveOutputs outputs_{};
  DriveInputs inputs_{};

  State state_ = State::NotReadyToSwitchOn;
  Mode mode_ = Mode::None;
  int initCount_ = 0;
  std::uint16_t previousControlword_ = 0;
  std::uint16_t errorCode_ = 0;
  std::uint16_t pendingFault_ = 0;
  bool latchedFault_ = false;

  double position_ = 0.0;
  double velocity_ = 0.0;

  // PP
  double ppTarget_ = 0.0;
  double ppVelocity_ = 0.0;
  double ppAcceleration_ = 0.0;
  double ppDeceleration_ = 0.0;
  bool setPointAcknowledge_ = false;
  bool targetReached_ = true;

  // CSP
  bool followingError_ = false;
};

}  // namespace cia402
