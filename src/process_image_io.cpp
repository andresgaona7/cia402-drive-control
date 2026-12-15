#include "cia402/process_image_io.hpp"

namespace cia402 {
namespace {

// Explicit little-endian access, independent of the host byte order and of
// alignment.
void put16(std::uint8_t* p, std::uint16_t v) {
  p[0] = static_cast<std::uint8_t>(v);
  p[1] = static_cast<std::uint8_t>(v >> 8);
}

void put32(std::uint8_t* p, std::uint32_t v) {
  for (int i = 0; i < 4; ++i) p[i] = static_cast<std::uint8_t>(v >> (8 * i));
}

std::uint16_t get16(const std::uint8_t* p) {
  return static_cast<std::uint16_t>(p[0] | (p[1] << 8));
}

std::uint32_t get32(const std::uint8_t* p) {
  std::uint32_t v = 0;
  for (int i = 0; i < 4; ++i) v |= static_cast<std::uint32_t>(p[i]) << (8 * i);
  return v;
}

}  // namespace

void ProcessImageDriveIo::pack(const DriveOutputs& o, std::uint8_t* b) {
  put16(b + 0, o.controlword);
  b[2] = static_cast<std::uint8_t>(o.modeOfOperation);
  put32(b + 3, static_cast<std::uint32_t>(o.targetPosition));
  put32(b + 7, o.profileVelocity);
  put32(b + 11, o.profileAcceleration);
  put32(b + 15, o.profileDeceleration);
}

DriveOutputs ProcessImageDriveIo::unpackOutputs(const std::uint8_t* b) {
  DriveOutputs o;
  o.controlword = get16(b + 0);
  o.modeOfOperation = static_cast<std::int8_t>(b[2]);
  o.targetPosition = static_cast<std::int32_t>(get32(b + 3));
  o.profileVelocity = get32(b + 7);
  o.profileAcceleration = get32(b + 11);
  o.profileDeceleration = get32(b + 15);
  return o;
}

void ProcessImageDriveIo::packInputs(const DriveInputs& i, std::uint8_t* b) {
  put16(b + 0, i.statusword);
  b[2] = static_cast<std::uint8_t>(i.modeDisplay);
  put32(b + 3, static_cast<std::uint32_t>(i.positionActual));
  put32(b + 7, static_cast<std::uint32_t>(i.velocityActual));
  put16(b + 11, i.errorCode);
}

DriveInputs ProcessImageDriveIo::unpackInputs(const std::uint8_t* b) {
  DriveInputs i;
  i.statusword = get16(b + 0);
  i.modeDisplay = static_cast<std::int8_t>(b[2]);
  i.positionActual = static_cast<std::int32_t>(get32(b + 3));
  i.velocityActual = static_cast<std::int32_t>(get32(b + 7));
  i.errorCode = get16(b + 11);
  return i;
}

DriveInputs ProcessImageDriveIo::read() const { return unpackInputs(inputs_); }

void ProcessImageDriveIo::write(const DriveOutputs& outputs) { pack(outputs, outputs_); }

}  // namespace cia402
