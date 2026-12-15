// Four simulated drives in cyclic synchronous position (CSP) mode, driven by a
// 1 ms loop. The master brings every drive to Operation enabled, streams a
// smooth back-and-forth trajectory to each one, then disables them and prints
// the loop timing and the largest following error per axis.
//
//   ./csp_multi_axis [seconds] [--rt]
//
// --rt asks for SCHED_FIFO and locked memory (Linux, with privileges).

#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "cia402/axis.hpp"
#include "cia402/cyclic_loop.hpp"
#include "cia402/simulated_drive.hpp"

using namespace cia402;

constexpr double kPi = 3.14159265358979323846;

int main(int argc, char** argv) {
  double seconds = 3.0;
  bool realtime = false;
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--rt") == 0) {
      realtime = true;
    } else {
      seconds = std::atof(argv[i]);
    }
  }
  if (realtime) {
    std::printf("real-time scheduling: %s\n",
                tryEnableRealtime() ? "on" : "not available, running best effort");
  }

  constexpr std::size_t kAxes = 4;
  constexpr double kDt = 0.001;
  const std::array<double, kAxes> amplitude{20'000, 40'000, 60'000, 80'000};  // counts
  const std::array<double, kAxes> frequency{0.5, 0.75, 1.0, 0.25};           // Hz

  std::array<SimulatedDrive, kAxes> drives{};
  std::array<Axis, kAxes> axes{Axis(drives[0]), Axis(drives[1]), Axis(drives[2]),
                               Axis(drives[3])};
  std::array<double, kAxes> start{};
  std::array<double, kAxes> maxError{};
  std::array<double, kAxes> peakSpeed{};

  for (auto& axis : axes) {
    axis.setMode(Mode::CyclicSynchronousPosition);
    axis.enable();
  }

  const auto motionCycles = static_cast<std::size_t>(seconds / kDt);
  std::size_t enabledAt = 0;
  bool allEnabled = false;
  bool done = false;

  CyclicLoop loop(std::chrono::microseconds(1000));
  const LoopStats stats = loop.run(
      [&](std::size_t cycle) {
        // 1. Master: read inputs, decide, write outputs.
        if (!allEnabled) {
          allEnabled = true;
          for (const auto& axis : axes) allEnabled = allEnabled && axis.isEnabled();
          if (allEnabled) {
            enabledAt = cycle;
            for (std::size_t i = 0; i < kAxes; ++i) start[i] = axes[i].position();
            std::printf("all %zu axes enabled after %zu cycles\n", kAxes, cycle);
          }
        }
        if (allEnabled) {
          const std::size_t n = cycle - enabledAt;
          const double t = static_cast<double>(n) * kDt;
          for (std::size_t i = 0; i < kAxes; ++i) {
            // 0 -> amplitude -> 0, smooth at both ends.
            const double s = 0.5 * (1.0 - std::cos(2.0 * kPi * frequency[i] * t));
            const auto target = static_cast<std::int32_t>(std::lround(start[i] + amplitude[i] * s));
            axes[i].setCspTarget(target);
          }
          if (n >= motionCycles && !done) {
            done = true;
            for (auto& axis : axes) axis.disable();
          }
        }
        std::array<std::int32_t, kAxes> sentLastCycle{};
        for (std::size_t i = 0; i < kAxes; ++i) {
          sentLastCycle[i] = axes[i].outputs().targetPosition;
        }
        for (auto& axis : axes) axis.update();
        if (allEnabled && !done) {
          // Following error as the master sees it: the position the drive
          // reports now against the target it was sent one cycle earlier.
          for (std::size_t i = 0; i < kAxes; ++i) {
            const double error = std::abs(sentLastCycle[i] - axes[i].position());
            const double speed = std::abs(axes[i].velocity());
            maxError[i] = std::max(maxError[i], error);
            peakSpeed[i] = std::max(peakSpeed[i], speed);
          }
        }

        // 2. Bus: in this simulation, one call per drive stands for the
        //    EtherCAT frame going round the ring.
        for (auto& drive : drives) drive.step(kDt);

        if (done) {
          bool allOff = true;
          for (const auto& axis : axes) allOff = allOff && axis.state() == State::SwitchOnDisabled;
          return !allOff;
        }
        for (const auto& axis : axes) {
          if (axis.hasFault()) {
            std::printf("axis fault, error code 0x%04X\n", axis.errorCode());
            return false;
          }
        }
        return true;
      },
      motionCycles + 1000);

  std::printf("\nloop: %s\n\n", stats.summary().c_str());
  std::printf("axis  amplitude  freq  peak speed  max following error  final state\n");
  for (std::size_t i = 0; i < kAxes; ++i) {
    std::printf("%4zu  %9.0f  %4.2f  %10.0f  %12.0f counts  %s\n", i, amplitude[i],
                frequency[i], peakSpeed[i], maxError[i],
                std::string(toString(axes[i].state())).c_str());
  }
  return 0;
}
