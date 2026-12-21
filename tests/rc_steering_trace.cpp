#include "salus_rc.hpp"
#include <cstdio>
using namespace salus;
#ifdef SALUS_RC_REFERENCE
#include "classic_rc_reference.hpp"
using Policy = ClassicSteering;
#else
using Policy = RcSteeringPolicy;
#endif
int main() {
  Policy p;
  RcInput rc;
  uint64_t now = 1000000;
  for (int i = 0; i < 600; ++i) {
    now += i % 2 ? 30000 : 20000;
    rc.timestamp_us = now;
    rc.valid = !(i >= 200 && i < 210);
    rc.steer = i < 60    ? 10
               : i < 130 ? 65
               : i < 200 ? 0
               : i < 260 ? -7
               : i < 350 ? -80
                         : 12;
    if (i >= 400 && i < 415)
      rc.timestamp_us = now - 60000;
    auto d = p.step(rc, now);
    printf("%d %d %d %d\n", d.command, d.offset, d.fresh, d.capturing_neutral);
  }
}
