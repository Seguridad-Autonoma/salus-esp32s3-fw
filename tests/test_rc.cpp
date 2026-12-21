#include "salus_controller.hpp"
#include "salus_rc.hpp"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <vector>
using namespace salus;
static std::vector<PpmSymbol> burst(std::vector<int> channels,
                                    uint8_t marker = 0) {
  std::vector<PpmSymbol> b;
  b.push_back({300, 3200, marker, uint8_t(1 - marker)});
  for (int v : channels)
    b.push_back(
        {300, static_cast<uint16_t>(v - 300), marker, uint8_t(1 - marker)});
  b.push_back({300, 0, marker, uint8_t(1 - marker)});
  return b;
}
int main() {
  assert(ppmToPercent(900) == -100 && ppmToPercent(1000) == -100 &&
         ppmToPercent(1500) == 0 && ppmToPercent(2000) == 100 &&
         ppmToPercent(2100) == 100);
  auto b = burst({1000, 2000, 1500, 1500, 2000, 1000, 1500, 1500});
  PpmDecoder d;
  assert(d.consume(b.data(), b.size(), 10000));
  assert(!d.snapshot(10000).input.valid);
  d.consume(b.data(), b.size(), 30000);
  assert(!d.snapshot(30000).input.valid);
  d.consume(b.data(), b.size(), 50000);
  auto s = d.snapshot(50000);
  assert(s.input.valid && s.channel_count == 8 && s.input.steer == -100 &&
         s.input.throttle == 100 && s.input.reverse_switch == 100 &&
         s.input.safety_switch == -100);
  assert(d.snapshot(125000).input.valid);
  assert(!d.snapshot(125001).input.valid);
  d.consume(b.data(), b.size(), 130000);
  assert(!d.snapshot(130000).input.valid);
  auto short_burst = burst({1500, 1500, 1500, 1500, 1500, 1500});
  assert(!d.consume(short_burst.data(), short_burst.size(), 150000));
  assert(!d.snapshot(150000).input.valid);
  b = burst(std::vector<int>(8, 1500), 1);
  for (int i = 0; i < 3; ++i)
    d.consume(b.data(), b.size(), 170000 + i * 20000);
  s = d.snapshot(210000);
  assert(s.input.valid && s.marker_level == 1);
  d.consume(nullptr, 1, 230000);
  assert(!d.snapshot(230000).input.valid);
  // Noise, zero duration and incomplete captures cannot authorize RC.
  PpmSymbol noise[]{{20, 30, 0, 1}, {800, 3000, 0, 1}};
  assert(!d.consume(noise, 2, 240000));
  PpmDecoder gap;
  for (int i = 0; i < 3; ++i)
    gap.consume(b.data(), b.size(), 1000000 + i * 20000);
  gap.consume(b.data(), b.size(), 1200000);
  assert(!gap.snapshot(1200000).input.valid);
  // One wire, full PPM mapping, fresh 50 ms consumed separately from receiver
  // 75 ms.
  RcInput rc;
  rc.valid = true;
  rc.timestamp_us = 1000000;
  RcDrivePolicy policy;
  RcSteeringPolicy steer;
  auto step = [&](uint64_t t, bool pi = false, bool enable = false,
                  bool stop = false, uint8_t brake = 0) {
    rc.timestamp_us = t;
    return policy.step(rc, pi, enable, stop, brake, 4.17f, t, .03f);
  };
  RcDriveDecision rd;
  for (int i = 0; i <= 10; ++i)
    rd = step(1000000 + i * 30000);
  assert(rd.armed && rd.requested);
  rc.throttle = 100;
  rd = step(1330000);
  assert(rd.shaped_target_mps > 0 && rd.shaped_target_mps <= .121f);
  auto latched = policy.step(rc, false, false, false, 0, 4.17f,
                             rc.timestamp_us + 60000, .03f);
  assert(latched.requested && latched.using_latch &&
         latched.shaped_target_mps == rd.shaped_target_mps);
  auto lost = policy.step(rc, false, false, false, 0, 4.17f,
                          rc.timestamp_us + 150001, .03f);
  assert(!lost.requested && !lost.armed);
  rd = step(1600000);
  assert(!rd.armed &&
         !rd.requested); // Reconnect with throttle high cannot arm.
  rc.throttle = 0;
  for (int i = 0; i < 30; ++i)
    rd = step(1630000 + i * 30000);
  assert(rd.armed);
  rd = step(2560000, true, false);
  assert(rd.requested); // Passive Jetson permits RC.
  rd = step(2590000, true, true);
  assert(!rd.requested && !rd.armed); // DRIVE_EN owns drive.
  rc.safety_switch = -100;
  rd = step(2620000, true, true);
  assert(rd.safety_lock && rd.brake_percent == 100 && !rd.requested);
  rc.safety_switch = 0;
  rd = step(2650000, true, false, true);
  assert(!rd.requested);
  // Negative filtered throttle is manual brake; release has reentry delay.
  RcDrivePolicy brakes;
  rc = {};
  rc.valid = true;
  for (int i = 0; i < 12; ++i) {
    rc.timestamp_us = 3000000 + i * 30000;
    rd = brakes.step(rc, false, false, false, 0, 4.17f, rc.timestamp_us, .03f);
  }
  rc.throttle = -100;
  rc.timestamp_us = 3360000;
  rd = brakes.step(rc, false, false, false, 0, 4.17f, rc.timestamp_us, .03f);
  assert(rd.manual_brake && rd.brake_percent == 100);
  rc.throttle = 0;
  bool reset = false;
  for (int i = 0; i < 10; ++i) {
    rc.timestamp_us += 30000;
    rd = brakes.step(rc, false, false, false, 0, 4.17f, rc.timestamp_us, .03f);
    reset |= rd.reset_speed;
  }
  assert(reset);
  // Steering reconnect capture, minimum sample count, offset and release.
  rc = {};
  rc.valid = true;
  rc.steer = 10;
  for (int i = 0; i <= 26; ++i) {
    rc.timestamp_us = 4000000 + i * 30000;
    auto st = steer.step(rc, rc.timestamp_us);
    assert(st.capturing_neutral);
  }
  rc.timestamp_us = 4810000;
  auto st = steer.step(rc, rc.timestamp_us);
  assert(!st.capturing_neutral && st.offset == 10 && st.command == 0);
  rc.steer = 60;
  rc.timestamp_us += 30000;
  assert(steer.step(rc, rc.timestamp_us).command == 50);
  assert(!steer.step(rc, rc.timestamp_us + 50001).fresh);
  // End-to-end synthetic PPM -> decoder -> controller -> inhibited output is
  // tested in control suite.
  puts("RC domain: PPM trust/polarity/channels, dropout/rearm, priority, brake "
       "and neutral passed");
}
