// One simulated drive in profile position (PP) mode. The example walks
// through the parts of CiA 402 a master has to get right:
//   1. the enable sequence (Shutdown -> Switch on -> Enable operation),
//   2. two point-to-point moves using the new-set-point handshake,
//   3. a fault in the middle of a move, a fault reset and a re-enable,
//   4. a quick stop.
// Every state change is printed with the control word that caused it.
//
// The bus is simulated without sleeping, so this runs instantly.

#include <cstdio>
#include <functional>
#include <string>

#include "cia402/axis.hpp"
#include "cia402/simulated_drive.hpp"

using namespace cia402;

namespace {

constexpr double kDt = 0.001;

struct Bench {
  SimulatedDrive drive;
  Axis axis{drive};
  std::size_t cycle = 0;
  State lastState = State::NotReadyToSwitchOn;

  void tick() {
    axis.update();
    drive.step(kDt);
    ++cycle;
    const State now = drive.state();
    if (now != lastState) {
      std::printf("  [%5zu ms] cw 0x%04X  %-22s -> %s\n", cycle,
                  axis.outputs().controlword, std::string(toString(lastState)).c_str(),
                  std::string(toString(now)).c_str());
      lastState = now;
    }
  }

  // Run until `done` is true; give up after `limit` cycles.
  bool runUntil(const std::function<bool()>& done, std::size_t limit = 10'000) {
    for (std::size_t i = 0; i < limit; ++i) {
      tick();
      if (done()) return true;
    }
    return false;
  }

  bool move(std::int32_t target) {
    ProfileMove m;
    m.target = target;
    m.velocity = 200'000;
    m.acceleration = 1'000'000;
    m.deceleration = 1'000'000;
    if (!axis.moveTo(m)) return false;
    const std::size_t begin = cycle;
    tick();  // let the master raise bit 4 before polling for completion
    const bool ok = runUntil([&] { return axis.moveDone(); });
    std::printf("  move to %d: %s in %zu ms, at %d\n", target, ok ? "done" : "timed out",
                cycle - begin, axis.position());
    return ok;
  }
};

}  // namespace

int main() {
  Bench b;

  std::puts("1. enable in PP mode");
  b.axis.setMode(Mode::ProfilePosition);
  b.axis.enable();
  b.runUntil([&] { return b.axis.isEnabled() && b.axis.modeDisplay() == Mode::ProfilePosition; });

  std::puts("2. two moves");
  b.move(100'000);
  b.move(-50'000);

  std::puts("3. fault during a move, reset, re-enable");
  ProfileMove m{200'000, 200'000, 1'000'000, 1'000'000};
  b.axis.moveTo(m);
  b.runUntil([&] { return b.axis.position() > 0; });
  b.drive.injectFault(error::kOvercurrent);
  b.runUntil([&] { return b.axis.hasFault(); });
  std::printf("  fault, error code 0x%04X at position %d\n", b.axis.errorCode(), b.axis.position());
  b.axis.resetFault();
  b.runUntil([&] { return b.axis.state() == State::SwitchOnDisabled; });
  std::puts("  fault cleared; the axis stays disabled until asked again");
  b.axis.enable();
  b.runUntil([&] { return b.axis.isEnabled(); });
  b.move(200'000);

  std::puts("4. quick stop during a move");
  b.axis.moveTo({0, 200'000, 1'000'000, 1'000'000});
  b.runUntil([&] { return b.axis.velocity() < -150'000; });
  std::printf("  quick stop at %d, velocity %d counts/s\n", b.axis.position(), b.axis.velocity());
  b.axis.quickStop();
  b.runUntil([&] { return b.axis.state() == State::SwitchOnDisabled; });
  std::printf("  stopped at %d\n", b.axis.position());
  return 0;
}
