#include <gtest/gtest.h>

#include <array>
#include <chrono>

#include "cia402/cyclic_loop.hpp"
#include "cia402/process_image_io.hpp"

using namespace cia402;

TEST(ProcessImage, OutputsAreLittleEndianAtFixedOffsets) {
  std::array<std::uint8_t, ProcessImageDriveIo::kOutputBytes> out{};
  std::array<std::uint8_t, ProcessImageDriveIo::kInputBytes> in{};
  ProcessImageDriveIo io(out.data(), in.data());

  DriveOutputs o;
  o.controlword = 0x001F;
  o.modeOfOperation = 1;
  o.targetPosition = -2;  // 0xFFFFFFFE
  o.profileVelocity = 0x01020304;
  o.profileAcceleration = 5;
  o.profileDeceleration = 6;
  io.write(o);

  const std::array<std::uint8_t, 19> expected{0x1F, 0x00, 0x01, 0xFE, 0xFF, 0xFF, 0xFF,
                                              0x04, 0x03, 0x02, 0x01, 0x05, 0x00, 0x00,
                                              0x00, 0x06, 0x00, 0x00, 0x00};
  EXPECT_EQ(out, expected);

  const DriveOutputs back = ProcessImageDriveIo::unpackOutputs(out.data());
  EXPECT_EQ(back.controlword, o.controlword);
  EXPECT_EQ(back.targetPosition, o.targetPosition);
  EXPECT_EQ(back.profileVelocity, o.profileVelocity);
}

TEST(ProcessImage, InputsRoundTrip) {
  std::array<std::uint8_t, ProcessImageDriveIo::kOutputBytes> out{};
  std::array<std::uint8_t, ProcessImageDriveIo::kInputBytes> in{};
  ProcessImageDriveIo io(out.data(), in.data());

  DriveInputs i;
  i.statusword = 0x1637;
  i.modeDisplay = 8;
  i.positionActual = -123'456;
  i.velocityActual = 98'765;
  i.errorCode = 0x8611;
  ProcessImageDriveIo::packInputs(i, in.data());

  EXPECT_EQ(in[0], 0x37);
  EXPECT_EQ(in[1], 0x16);
  const DriveInputs r = io.read();
  EXPECT_EQ(r.statusword, i.statusword);
  EXPECT_EQ(r.modeDisplay, i.modeDisplay);
  EXPECT_EQ(r.positionActual, i.positionActual);
  EXPECT_EQ(r.velocityActual, i.velocityActual);
  EXPECT_EQ(r.errorCode, i.errorCode);
}

TEST(LoopStats, ComputedFromPeriods) {
  // 100 periods: 98 exact, one 30 us late, one 10 us early.
  std::vector<double> periods(100, 1000.0);
  periods[10] = 1030.0;
  periods[20] = 990.0;
  const LoopStats s = computeStats(periods, 1000.0, 2, 42.0);
  EXPECT_EQ(s.cycles, 100u);
  EXPECT_EQ(s.overruns, 2u);
  EXPECT_DOUBLE_EQ(s.minPeriodUs, 990.0);
  EXPECT_DOUBLE_EQ(s.maxPeriodUs, 1030.0);
  EXPECT_DOUBLE_EQ(s.meanPeriodUs, 1000.2);
  EXPECT_DOUBLE_EQ(s.maxJitterUs, 30.0);
  EXPECT_DOUBLE_EQ(s.p99JitterUs, 10.0);
  EXPECT_DOUBLE_EQ(s.maxBodyUs, 42.0);
}

TEST(CyclicLoop, RunsAndStopsWhenBodyReturnsFalse) {
  CyclicLoop loop(std::chrono::microseconds(500));
  std::size_t calls = 0;
  const LoopStats s = loop.run(
      [&](std::size_t i) {
        ++calls;
        return i < 19;
      },
      1000);
  EXPECT_EQ(calls, 20u);
  EXPECT_EQ(s.cycles, 19u);  // periods are measured between wake-ups
  // Loose bound: CI machines are not real-time.
  EXPECT_GT(s.meanPeriodUs, 400.0);
}
