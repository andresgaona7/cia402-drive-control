// IDriveIo on top of a raw EtherCAT process image.
//
// This is where a real EtherCAT master plugs in. Open-source masters such as
// SOEM expose each slave's mapped PDOs as plain byte buffers
// (`ec_slave[i].outputs` and `ec_slave[i].inputs` in SOEM). This class packs
// DriveOutputs into those bytes and unpacks DriveInputs from them, using the
// fixed PDO layout below. It has no dependency on any master library, so it
// builds and is tested without hardware; see the README for how it would be
// wired to SOEM.
//
// The drive must be configured (in its PDO assignment, 0x1C12/0x1C13) with
// exactly this mapping, in this order:
//
//   RxPDO (master -> drive), 19 bytes        TxPDO (drive -> master), 13 bytes
//   off  object  type                         off  object  type
//    0   0x6040  UINT16 controlword            0   0x6041  UINT16 statusword
//    2   0x6060  INT8   mode of operation      2   0x6061  INT8   mode display
//    3   0x607A  INT32  target position        3   0x6064  INT32  position actual
//    7   0x6081  UINT32 profile velocity       7   0x606C  INT32  velocity actual
//   11   0x6083  UINT32 profile acceleration  11   0x603F  UINT16 error code
//   15   0x6084  UINT32 profile deceleration
//
// EtherCAT process data is little-endian.
#pragma once

#include <cstddef>
#include <cstdint>

#include "cia402/drive_io.hpp"

namespace cia402 {

class ProcessImageDriveIo : public IDriveIo {
 public:
  static constexpr std::size_t kOutputBytes = 19;
  static constexpr std::size_t kInputBytes = 13;

  // `outputs` must hold kOutputBytes and `inputs` kInputBytes. The buffers
  // belong to the master; this class only reads and writes them.
  ProcessImageDriveIo(std::uint8_t* outputs, const std::uint8_t* inputs)
      : outputs_(outputs), inputs_(inputs) {}

  DriveInputs read() const override;
  void write(const DriveOutputs& outputs) override;

  // Exposed for tests and for code that builds the image itself.
  static void pack(const DriveOutputs& outputs, std::uint8_t* bytes);
  static DriveInputs unpackInputs(const std::uint8_t* bytes);
  static void packInputs(const DriveInputs& inputs, std::uint8_t* bytes);
  static DriveOutputs unpackOutputs(const std::uint8_t* bytes);

 private:
  std::uint8_t* outputs_;
  const std::uint8_t* inputs_;
};

}  // namespace cia402
