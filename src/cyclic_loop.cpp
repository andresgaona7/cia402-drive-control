#include "cia402/cyclic_loop.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <thread>

#if defined(__linux__)
#include <sched.h>
#include <sys/mman.h>
#endif

namespace cia402 {

using Clock = std::chrono::steady_clock;

namespace {
double toUs(Clock::duration d) {
  return std::chrono::duration<double, std::micro>(d).count();
}
}  // namespace

LoopStats computeStats(const std::vector<double>& periodsUs, double nominalUs,
                       std::size_t overruns, double maxBodyUs) {
  LoopStats s;
  s.cycles = periodsUs.size();
  s.overruns = overruns;
  s.periodUs = nominalUs;
  s.maxBodyUs = maxBodyUs;
  if (periodsUs.empty()) return s;

  const auto [lo, hi] = std::minmax_element(periodsUs.begin(), periodsUs.end());
  s.minPeriodUs = *lo;
  s.maxPeriodUs = *hi;
  double sum = 0.0;
  std::vector<double> jitter;
  jitter.reserve(periodsUs.size());
  for (double p : periodsUs) {
    sum += p;
    jitter.push_back(std::abs(p - nominalUs));
  }
  s.meanPeriodUs = sum / static_cast<double>(periodsUs.size());
  std::sort(jitter.begin(), jitter.end());
  s.maxJitterUs = jitter.back();
  const auto idx = static_cast<std::size_t>(
      std::ceil(0.99 * static_cast<double>(jitter.size()))) - 1;
  s.p99JitterUs = jitter[std::min(idx, jitter.size() - 1)];
  return s;
}

LoopStats CyclicLoop::run(const std::function<bool(std::size_t)>& body,
                          std::size_t maxCycles) {
  std::vector<double> periods;
  periods.reserve(maxCycles);
  std::size_t overruns = 0;
  double maxBody = 0.0;

  auto deadline = Clock::now() + period_;
  Clock::time_point lastWake{};
  for (std::size_t i = 0; i < maxCycles; ++i) {
    std::this_thread::sleep_until(deadline);
    const auto wake = Clock::now();
    if (i > 0) periods.push_back(toUs(wake - lastWake));
    lastWake = wake;

    const bool keepGoing = body(i);
    const auto done = Clock::now();
    maxBody = std::max(maxBody, toUs(done - wake));

    deadline += period_;
    if (done > deadline) {
      // Missed at least one deadline: count it and skip ahead instead of
      // running a burst of late cycles.
      ++overruns;
      while (deadline <= done) deadline += period_;
    }
    if (!keepGoing) break;
  }
  return computeStats(periods, toUs(period_), overruns, maxBody);
}

std::string LoopStats::summary() const {
  char buf[320];
  std::snprintf(buf, sizeof buf,
                "cycles %zu, period %.0f us (measured min %.1f / mean %.1f / max %.1f), "
                "jitter p99 %.1f us, max %.1f us, overruns %zu, longest body %.1f us",
                cycles, periodUs, minPeriodUs, meanPeriodUs, maxPeriodUs, p99JitterUs,
                maxJitterUs, overruns, maxBodyUs);
  return buf;
}

bool tryEnableRealtime(int priority) {
#if defined(__linux__)
  sched_param param{};
  param.sched_priority = priority;
  if (sched_setscheduler(0, SCHED_FIFO, &param) != 0) return false;
  if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) return false;
  return true;
#else
  (void)priority;
  return false;
#endif
}

}  // namespace cia402
