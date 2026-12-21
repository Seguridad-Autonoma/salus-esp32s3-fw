#include "salus_rc.hpp"
#include <cstdio>
using namespace salus;
#ifdef SALUS_RC_REFERENCE
#include "classic_rc_reference.hpp"
using Policy = ClassicDrive;
#else
using Policy = RcDrivePolicy;
#endif
int main() {
  Policy p;
  RcInput rc;
  rc.valid = true;
  for (int i = 0; i < 800; ++i) {
    uint64_t now = 1000000 + i * 30000;
    rc.timestamp_us = now;
    rc.throttle = i < 35    ? 0
                  : i < 65  ? 60
                  : i < 83  ? -60
                  : i < 120 ? 0
                  : i < 180 ? 80
                  : i < 220 ? 0
                  : i < 400 ? 40
                            : 0;
    rc.steer = i % 50;
    rc.safety_switch = i >= 230 && i < 245 ? -100 : 0;
    rc.reverse_switch = i >= 100 && i < 220 ? 100 : -100;
    if (i >= 150 && i < 165) {
      rc.timestamp_us = 1000000 + 149 * 30000;
      rc.valid = true;
    } else
      rc.valid = true;
    if (i >= 500 && i < 510)
      rc.valid = false;
    bool pi = i >= 300 && i < 420;
    bool enable = pi && i >= 320 && i < 380;
    bool stop = i >= 390 && i < 395;
    uint8_t brake = i >= 400 && i < 405 ? 50 : 0;
    auto d = p.step(rc, pi, enable, stop, brake, 4.17f, now, .03f);
    printf("%d %d %d %d %d %d %d %d %d %d %d %d %d %.9g %.9g %.9g\n", d.fresh,
           d.safety_lock, d.authority_allowed, d.armed, d.reverse_switch,
           d.reverse_requested, d.requested, d.using_latch, d.manual_brake,
           d.reset_speed, d.filtered_throttle, d.normalized_throttle,
           d.brake_percent, d.raw_target_mps, d.shaped_target_mps,
           d.signed_target_mps);
  }
}
