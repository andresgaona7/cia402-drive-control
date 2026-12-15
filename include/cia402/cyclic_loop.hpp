// A fixed-rate loop that records how well it kept its period.
//
// It sleeps until absolute deadlines (start + n * period), so timing errors
// do not add up from one cycle to the next. On a normal desktop OS this is
// best effort; on Linux with PREEMPT_RT, call tryEnableRealtime() first to get
// a real-time priority and locked memory.
#pragma once

#include <chrono>
#include <cstddef>
#include <functional>
#include <string>
#include <vector>

namespace cia402 {

struct LoopStats {
  std::size_t cycles = 0;
  std::size_t overruns = 0;   // cycles whose body ran past the next deadline
  double periodUs = 0.0;      // nominal
  double minPeriodUs = 0.0;   // measured wake-to-wake
  double maxPeriodUs = 0.0;
  double meanPeriodUs = 0.0;
  double p99JitterUs = 0.0;   // 99th percentile of |measured - nominal|
  double maxJitterUs = 0.0;
  double maxBodyUs = 0.0;     // longest time spent in the loop body

  std::string summary() const;
};

class CyclicLoop {
 public:
  explicit CyclicLoop(std::chrono::nanoseconds period) : period_(period) {}

  // Calls `body` once per period until it returns false or `maxCycles`
  // cycles have run. `body` receives the cycle index.
  LoopStats run(const std::function<bool(std::size_t)>& body,
                std::size_t maxCycles);

 private:
  std::chrono::nanoseconds period_;
};

// Linux only: SCHED_FIFO at `priority` and mlockall(). Returns false
// elsewhere or without the needed privileges.
bool tryEnableRealtime(int priority = 80);

// Turns a list of wake-to-wake periods into statistics. Separate from
// CyclicLoop so it can be tested without timing.
LoopStats computeStats(const std::vector<double>& periodsUs, double nominalUs,
                       std::size_t overruns, double maxBodyUs);

}  // namespace cia402
