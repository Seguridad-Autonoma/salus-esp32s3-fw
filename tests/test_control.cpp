#include "salus_config.hpp"
#include "salus_controller.hpp"
#include "salus_outputs.hpp"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>
using namespace salus;
static bool near(float a, float b, float epsilon = .0001f) {
  return fabsf(a - b) < epsilon;
}
static SensorSnapshot sensors(uint64_t now) {
  SensorSnapshot s;
  s.timestamp_us = now;
  s.angle.valid = true;
  s.angle.degrees = 240;
  s.angle.timestamp_us = now;
  s.limits_valid = true;
  s.hall.driver_ready = true;
  return s;
}
struct Sink : OutputSink {
  std::vector<std::string> calls;
  bool fail = false;
  bool inhibit() override {
    calls.push_back("inhibit");
    return true;
  }
  bool bridge(uint8_t l, uint8_t r) override {
    assert(!(l && r));
    calls.push_back("bridge:" + std::to_string(l) + "," + std::to_string(r));
    return !fail;
  }
  bool throttle(uint8_t d) override {
    calls.push_back("throttle:" + std::to_string(d));
    return true;
  }
  bool servo(unsigned i, uint16_t) override {
    calls.push_back("servo:" + std::to_string(i));
    return true;
  }
  bool relay(uint8_t) override {
    calls.push_back("relay");
    return true;
  }
};
int main() {
  // Invalid I2C is never a zero angle; a later success recovers.
  AngleSample a;
  decodeAngle(a, true, 0xf, 0xff, 100, 0);
  assert(a.valid && near(a.degrees, 359.912109f));
  decodeAngle(a, false, 0, 0, 200, 42);
  assert(!a.valid && a.error == 42 && a.errors == 1);
  decodeAngle(a, true, 0, 0, 300, 0);
  assert(a.valid && near(a.degrees, 0));
  assert(!angleFresh(a, 90301));
  assert(!angleFresh(a, 299));
  HallDecoder h;
  h.start(1);
  h.edge(5, 1000);
  h.edge(4, 2000);
  auto hs = h.snapshot(2500);
  assert(hs.valid && hs.direction == -1 && near(hs.motor_rpm, -2500) &&
         near(hs.speed_mps, -5.890486f));
  assert(!h.snapshot(502001).valid);
  h.edge(7, 3000);
  h.edge(0, 4000);
  assert(h.snapshot(4000).invalid_state == 2);
  h.start(1);
  h.edge(3, 100);
  h.edge(2, 1100);
  assert(h.snapshot(1200).direction == 1);
  h.edge(4, 1300);
  assert(h.snapshot(1400).invalid_jump == 1);
  assert(near(computeAngleError(1, 359), 2));
  assert(near(computeAngleError(359, 1), -2));
  SteeringCalibrationData sc;
  assert(steeringCalibrationApply(sc, 350, 30, 0, 0));
  assert(near(sc.adjustedCenterDeg, 10));
  assert(near(mapRcValueToAngle(-100, sc, 240, 40), 350));
  PidController p;
  p.setTunings(6, 6, 0);
  p.setIntegralLimits(-50, 50);
  p.setOutputLimits(-100, 100);
  p.setEnabled(true);
  assert(p.update(100, .03f) == 100);
  p.reset();
  assert(p.update(0, .03f) == 0);
  ReverseState r;
  r.update(true, 1000);
  assert(r.phase == ReverseState::Before && !r.reverse);
  r.update(true, 300999);
  assert(!r.reverse);
  r.update(true, 301000);
  assert(r.reverse && r.phase == ReverseState::After);
  r.update(true, 601000);
  assert(r.phase == ReverseState::Idle);
  // Explicit calibration right -> release -> left -> release, with finite
  // bounds.
  SteeringCalibrationMachine machine;
  SteeringCalibrationData actual;
  assert(machine.start(1000));
  auto s = sensors(1000);
  assert(machine.step(s, 1000, actual) == 65);
  s = sensors(2000);
  s.angle.degrees = 280;
  s.limit_right = true;
  assert(machine.step(s, 2000, actual) == 0);
  s = sensors(52000);
  assert(machine.step(s, 52000, actual) == 0);
  s = sensors(53000);
  s.angle.degrees = 200;
  s.limit_left = true;
  assert(machine.step(s, 53000, actual) == 0);
  s = sensors(103000);
  assert(machine.step(s, 103000, actual) == 0);
  assert(machine.phase == SteeringCalibrationMachine::Complete &&
         actual.hasCalibration);
  machine.start(200000);
  s = sensors(200000);
  s.angle.valid = false;
  assert(machine.step(s, 200000, actual) == 0 &&
         machine.phase == SteeringCalibrationMachine::Failed);
  // Fresh Jetson, source loss, estop and directional limit inhibition.
  Controller c;
  Command cmd;
  cmd.valid = cmd.enabled = true;
  cmd.steer = 100;
  cmd.speed_mps = 1;
  cmd.timestamp_us = 1000000;
  s = sensors(1000000);
  auto out = c.step(cmd, {}, s, 1000000);
  assert(out.source == Source::Jetson && out.steering_percent > 0);
  s = sensors(1030000);
  s.limit_right = true;
  cmd.timestamp_us = 1030000;
  out = c.step(cmd, {}, s, 1030000);
  assert(out.steering_percent == 0);
  s = sensors(1060000);
  s.limit_right = true;
  cmd.steer = -100;
  cmd.timestamp_us = 1060000;
  out = c.step(cmd, {}, s, 1060000);
  assert(out.steering_percent < 0);
  cmd.estop = true;
  cmd.timestamp_us = 1090000;
  s = sensors(1090000);
  out = c.step(cmd, {}, s, 1090000);
  assert(out.throttle_percent == 0 && out.steering_percent == 0 &&
         out.brake_percent == 100);
  cmd.estop = false;
  s = sensors(1250000);
  out = c.step(cmd, {}, s, 1250000);
  assert(out.source == Source::None && out.throttle_percent == 0);
  // RC lock still overrides Jetson, even before physical PPM integration.
  RcInput rc;
  rc.valid = true;
  rc.timestamp_us = 1280000;
  rc.safety_switch = -100;
  cmd.timestamp_us = 1280000;
  s = sensors(1280000);
  out = c.step(cmd, rc, s, 1280000);
  assert(out.inhibit == Inhibit::RcLock && out.brake_percent == 100);
  // Jetson steering authority is independent of DRIVE_EN; no fabricated RC.
  Controller steering_only;
  cmd = {};
  cmd.valid = true;
  cmd.steer = 80;
  cmd.timestamp_us = 2000000;
  s = sensors(2000000);
  out = steering_only.step(cmd, {}, s, 2000000);
  assert(out.source == Source::None && out.throttle_percent == 0 &&
         out.steering_percent > 0);
  // Future timestamps cannot create authority; backwards clock cuts both paths.
  Controller clock_test;
  cmd.enabled = true;
  cmd.timestamp_us = 3000001;
  s = sensors(3000000);
  out = clock_test.step(cmd, {}, s, 3000000);
  assert(out.source == Source::None);
  cmd.timestamp_us = 2990000;
  s = sensors(2990000);
  out = clock_test.step(cmd, {}, s, 2990000);
  assert(out.inhibit == Inhibit::Timing && out.steering_percent == 0 &&
         out.throttle_percent == 0);
  // Missing Hall driver must not use launch grace to permit throttle.
  Controller no_hall;
  cmd.timestamp_us = 4000000;
  cmd.speed_mps = 1;
  s = sensors(4000000);
  s.hall.driver_ready = false;
  out = no_hall.step(cmd, {}, s, 4000000);
  assert(out.inhibit == Inhibit::Feedback && out.throttle_percent == 0);
  // Reverse target is bounded to 1.30 m/s and cannot bypass relay delays.
  Controller reversing;
  cmd.reverse = true;
  cmd.speed_mps = 4;
  for (int i = 0; i < 40; ++i) {
    uint64_t t = 5000000 + i * 30000;
    cmd.timestamp_us = t;
    s = sensors(t);
    s.hall.has_transition = true;
    s.hall.valid = true;
    s.hall.ok = i + 1;
    s.hall.speed_mps = -.5f;
    out = reversing.step(cmd, {}, s, t);
    if (i < 20)
      assert(out.throttle_percent == 0);
  }
  assert(out.reverse && !out.switching && out.speed.targetRampedMps <= 1.3001f);
  HallDecoder long_clock;
  long_clock.start(1);
  long_clock.edge(5, 0xffffffffULL - 100);
  long_clock.edge(4, 0x100000000ULL + 900);
  assert(long_clock.snapshot(0x100000000ULL + 1000).valid);
  // Full synthetic PPM on ONE wire -> trust -> RC arbitration -> shadow sink.
  PpmDecoder ppm;
  Controller ppm_control;
  PpmSymbol ppm_symbols[10]{};
  auto frame = [&](int throttle, int ch6, uint64_t t) {
    ppm_symbols[0] = {300, 3200, 0, 1};
    for (int j = 0; j < 8; ++j) {
      int pulse = j == 1 ? throttle : j == 5 ? ch6 : 1500;
      ppm_symbols[j + 1] = {300, (uint16_t)(pulse - 300), 0, 1};
    }
    ppm_symbols[9] = {300, 0, 0, 1};
    ppm.consume(ppm_symbols, 10, t);
    return ppm.snapshot(t).input;
  };
  Command no_pi;
  for (int i = 0; i < 40; ++i) {
    uint64_t t = 7000000 + i * 30000;
    auto input = frame(1500, 1500, t);
    out = ppm_control.step(no_pi, input, sensors(t), t);
  }
  assert(out.source == Source::RC && out.rc.armed);
  for (int i = 0; i < 20; ++i) {
    uint64_t t = 8200000 + i * 30000;
    auto input = frame(1800, 1500, t);
    out = ppm_control.step(no_pi, input, sensors(t), t);
  }
  assert(out.source == Source::RC && out.throttle_percent > 0);
  auto blocked =
      planOutputs(out, sensors(out.timestamp_us), OutputMapping{}, false);
  Sink shadow;
  assert(!blocked.enabled && applyOutputs(blocked, shadow) &&
         shadow.calls.back() == "inhibit");
  auto safety = frame(1800, 1000, 8800000);
  out = ppm_control.step(no_pi, safety, sensors(8800000), 8800000);
  assert(out.inhibit == Inhibit::RcLock && out.throttle_percent == 0 &&
         out.steering_percent == 0 && out.brake_percent == 100);
  // PID state machine: grace, one bounded assist, lockout, then neutral
  // release.
  SpeedController speed;
  assert(speed.init(defaults::speed_tunings, defaults::speed_config));
  SpeedPidControlOutput sp;
  bool assist = false, locked = false;
  for (int i = 0; i < 200; ++i) {
    assert(speed.compute(1, 0, false, true, .03f, sp));
    assist |= sp.stallAssistActive;
    locked |= sp.stallLockoutActive;
  }
  assert(assist && locked && sp.throttlePercent == 0);
  speed.compute(0, 0, true, false, .03f, sp);
  speed.compute(1, 0, true, false, .03f, sp);
  assert(!sp.stallLockoutActive);
  for (int i = 0; i < 200; ++i)
    speed.compute(.5f, 3, true, false, .03f, sp);
  assert(sp.overspeedActive && sp.throttlePercent == 0 && sp.brakePercent > 0);
  speed.reset();
  bool failed = false;
  for (int i = 0; i < 200; ++i) {
    speed.compute(1, 0, false, false, .03f, sp);
    if (sp.failsafeActive) {
      failed = true;
      assert(sp.throttlePercent == 0);
    }
  }
  assert(failed);
  // Config roundtrip, corruption/version failure leave existing state
  // untouched.
  auto cfg = defaultConfig(), restored = defaultConfig();
  unsigned char record[configRecordSize];
  assert(encodeConfig(cfg, record, sizeof(record)));
  assert(decodeConfig(record, sizeof(record), restored));
  assert(near(restored.speed.maxSpeedMps, 4.17f));
  record[20] ^= 1;
  restored.speed.maxSpeedMps = 2;
  assert(!decodeConfig(record, sizeof(record), restored));
  assert(restored.speed.maxSpeedMps == 2);
  assert(!decodeConfig(record, sizeof(record) - 1, restored));
  cfg.speed.maxSpeedMps = NAN;
  assert(!encodeConfig(cfg, record, sizeof(record)));
  OutputMapping m;
  assert(!m.valid());
  m.servo_a_pin = 40;
  m.servo_b_pin = 41;
  m.reverse_bit = 0;
  m.hazard_bit = 1;
  m.allowed_relay_mask = 3;
  assert(m.valid());
  assert(throttleDuty(0) == 62 && throttleDuty(15) == 62 &&
         throttleDuty(100) == 228 && throttleDuty(NAN) == 62);
  assert(servoPulse(0) == 500 && servoPulse(180) == 2500);
  out = {};
  out.inhibit = Inhibit::None;
  out.steering_percent = 100;
  out.throttle_percent = 100;
  s = sensors(0);
  auto op = planOutputs(out, s, m, true);
  assert(op.right_duty == 255 && op.left_duty == 0 && op.throttle_duty == 228);
  out.brake_percent = 100;
  op = planOutputs(out, s, m, true);
  assert(op.throttle_duty == 62 && op.servo_a_us == 1722 &&
         op.servo_b_us == 777);
  Sink sink;
  assert(applyOutputs(op, sink));
  assert(sink.calls.front() == "bridge:0,0" && sink.calls[1] == "relay");
  sink.fail = true;
  assert(!applyOutputs(op, sink));
  assert(sink.calls.back() == "inhibit");
  sink.calls.clear();
  op = planOutputs(out, s, m, false);
  assert(!op.enabled && applyOutputs(op, sink));
  assert(sink.calls.size() == 1 && sink.calls[0] == "inhibit");
  printf("sensors/control/config/output domain tests passed\n");
}
