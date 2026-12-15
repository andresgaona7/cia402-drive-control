// The process data exchanged with one drive every bus cycle, and the
// interface that hides where it comes from (a simulated drive here, an
// EtherCAT master on real hardware).
#pragma once

#include <cstdint>

namespace cia402 {

// Master -> drive (RxPDO from the drive's point of view).
struct DriveOutputs {
  std::uint16_t controlword = 0;          // 0x6040
  std::int8_t modeOfOperation = 0;        // 0x6060
  std::int32_t targetPosition = 0;        // 0x607A, counts
  std::uint32_t profileVelocity = 0;      // 0x6081, counts/s (PP)
  std::uint32_t profileAcceleration = 0;  // 0x6083, counts/s^2 (PP)
  std::uint32_t profileDeceleration = 0;  // 0x6084, counts/s^2 (PP)
};

// Drive -> master (TxPDO from the drive's point of view).
struct DriveInputs {
  std::uint16_t statusword = 0;        // 0x6041
  std::int8_t modeDisplay = 0;         // 0x6061
  std::int32_t positionActual = 0;     // 0x6064, counts
  std::int32_t velocityActual = 0;     // 0x606C, counts/s
  std::uint16_t errorCode = 0;         // 0x603F
};

// One drive's slice of the process image. The master reads the inputs the
// drive sent in the last cycle and writes the outputs for the next one.
class IDriveIo {
 public:
  virtual ~IDriveIo() = default;
  virtual DriveInputs read() const = 0;
  virtual void write(const DriveOutputs& outputs) = 0;
};

}  // namespace cia402
