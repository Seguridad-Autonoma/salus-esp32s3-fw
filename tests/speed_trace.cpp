#include <cmath>
#include <cstdio>
#ifdef SALUS_LEGACY
#include "salus_defaults.hpp"
#include "speed_pid.h"
using namespace salus;
#else
#include "salus_defaults.hpp"
#include "salus_speed.hpp"
using namespace salus;
#endif
int main() {
#ifndef SALUS_LEGACY
  SpeedController controller;
  controller.init(defaults::speed_tunings, defaults::speed_config);
#else
  speedPidInit(defaults::speed_tunings, defaults::speed_config);
#endif
  for (int i = 0; i < 1800; ++i) {
    float target = i < 300 ? 1 : i < 500 ? 0 : i < 900 ? 2 : i < 1300 ? .5f : 1;
    float measured = i < 300    ? i * .003f
                     : i < 500  ? 0
                     : i < 900  ? 1.4f
                     : i < 1300 ? 2.5f
                                : 0;
    bool feedback = i < 1350;
    bool stall = i >= 1500;
    SpeedPidControlOutput o;
#ifdef SALUS_LEGACY
    speedPidCompute(target, measured, feedback, stall, .03f, o, 2.5f);
#else
    controller.compute(target, measured, feedback, stall, .03f, o, 2.5f);
#endif
    printf("%d %.9g %.9g %.9g %.9g %.9g %.9g %.9g %d %d %d\n", int(o.mode),
           o.throttlePercent, o.brakePercent, o.targetRampedMps,
           o.measuredFilteredMps, o.pTerm, o.iTerm, o.dTerm,
           o.stallAssistActive, o.stallLockoutActive, o.launchAssistActive);
  }
}
