#include "salus_config.hpp"
#include <cstring>
namespace salus {
static constexpr uint32_t magic = 0x53414c33, version = 1;
static uint32_t crc(const unsigned char *p, size_t n) {
  uint32_t c = ~0u;
  for (size_t i = 0; i < n; ++i) {
    c ^= p[i];
    for (int b = 0; b < 8; ++b)
      c = (c >> 1) ^ (0xedb88320u & -(c & 1));
  }
  return ~c;
}
static void u32(unsigned char *p, uint32_t v) {
  for (int i = 0; i < 4; ++i)
    p[i] = v >> (8 * i);
}
static uint32_t read(const unsigned char *p) {
  return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) |
         (uint32_t(p[3]) << 24);
}
ControlConfig defaultConfig() {
  ControlConfig c{};
  c.tunings = defaults::speed_tunings;
  c.speed = defaults::speed_config;
  steeringCalibrationApply(c.steering, 200, 280, 0, 0);
  c.steering.hasCalibration = false;
  return c;
}
bool validConfig(const ControlConfig &c) {
  return SpeedController::valid(c.tunings, c.speed) &&
         steeringCalibrationValid(c.steering) && c.steering_settings.valid();
}
bool encodeConfig(const ControlConfig &c, unsigned char *out, size_t size) {
  if (!out || size != configRecordSize || !validConfig(c))
    return false;
  memset(out, 0, size);
  u32(out, magic);
  u32(out + 4, version);
  u32(out + 8, sizeof(c));
  memcpy(out + 12, &c, sizeof(c));
  u32(out + size - 4, crc(out, size - 4));
  return true;
}
bool decodeConfig(const unsigned char *data, size_t n, ControlConfig &out) {
  if (!data || n != configRecordSize || read(data) != magic ||
      read(data + 4) != version || read(data + 8) != sizeof(out) ||
      read(data + n - 4) != crc(data, n - 4))
    return false;
  // Reject invalid bool object representations before copying a damaged blob.
  const size_t b[] = {offsetof(ControlConfig, speed) +
                          offsetof(SpeedPidConfig, throttleBaseEnable),
                      offsetof(ControlConfig, steering) +
                          offsetof(SteeringCalibrationData, initialized),
                      offsetof(ControlConfig, steering) +
                          offsetof(SteeringCalibrationData, hasCalibration)};
  for (auto offset : b)
    if (data[12 + offset] > 1)
      return false;
  ControlConfig c{};
  memcpy(&c, data + 12, sizeof(c));
  if (!validConfig(c))
    return false;
  out = c;
  return true;
}
} // namespace salus
