#!/usr/bin/env python3
"""Compile pure domains with sanitizers; compare speed PID to classic 037c1ed."""
from pathlib import Path
import subprocess
import tempfile
import re
import json
root=Path(__file__).resolve().parents[1]
legacy=root.parent/'ESP32_SALUS'

def run(args, **kw):
    return subprocess.run([str(a) for a in args],check=True,**kw)

with tempfile.TemporaryDirectory(prefix='salus-control-') as directory:
    tmp=Path(directory)
    includes=[root/'components'/c/'include' for c in ('salus_control','salus_sensors','salus_outputs','salus_config','salus_rc')]
    flags=['g++','-std=c++17','-Wall','-Wextra','-Werror','-fsanitize=address,undefined','-fno-omit-frame-pointer','-g']
    for inc in includes:flags+=['-I',inc]
    sources=[root/'components/salus_control'/f for f in ('salus_speed.cpp','salus_steering.cpp','salus_controller.cpp')]
    sources += [root/'components/salus_rc/salus_ppm.cpp',root/'components/salus_rc/salus_rc_policy.cpp']
    sources += [root/'components/salus_sensors/salus_sensors_core.cpp',root/'components/salus_outputs/salus_outputs_core.cpp',root/'components/salus_config/salus_config_core.cpp']
    run(flags+sources+[root/'tests/test_control.cpp','-o',tmp/'test'])
    run([tmp/'test'])
    run(['cc','-std=c11','-Wall','-Wextra','-Werror','-fsanitize=address,undefined',
         '-I',root/'tests/stubs/bus','-I',root/'components/salus_bus/include',
         root/'components/salus_bus/salus_bus.c',root/'tests/test_bus.c','-o',tmp/'bus'])
    run([tmp/'bus'])
    run(flags+['-I',root/'tests/stubs/nvs']+sources+
        [root/'components/salus_config/salus_config_nvs.cpp',root/'tests/test_config_nvs.cpp','-o',tmp/'nvs'])
    run([tmp/'nvs'])
    # Arduino/Preferences are stubs only in the reference executable. The actual
    # classical speed_pid.cpp is compiled unchanged; absent NVS selects defaults.
    stub=tmp/'stub';(stub/'freertos').mkdir(parents=True)
    (stub/'Arduino.h').write_text('#pragma once\n#include <cstdint>\n#include <cmath>\n#include <algorithm>\n')
    (stub/'freertos/FreeRTOS.h').write_text('#pragma once\nusing portMUX_TYPE=int;\n#define portMUX_INITIALIZER_UNLOCKED 0\n#define portENTER_CRITICAL(x) ((void)(x))\n#define portEXIT_CRITICAL(x) ((void)(x))\n')
    (stub/'Preferences.h').write_text('''#pragma once
#include <cstdint>
struct Preferences {
 bool begin(const char*,bool){return false;} void end(){}
 uint32_t getUInt(const char*,uint32_t v){return v;} float getFloat(const char*,float v){return v;}
 uint16_t getUShort(const char*,uint16_t v){return v;} bool getBool(const char*,bool v){return v;}
 void putUInt(const char*,uint32_t){} void putFloat(const char*,float){} void putUShort(const char*,uint16_t){} void putBool(const char*,bool){}
};
''')
    # Namespaced type declarations avoid collisions with the reference header.
    defaults=(root/'components/salus_control/include/salus_defaults.hpp').read_text()
    ref=tmp/'ref';ref.mkdir()
    (ref/'salus_defaults.hpp').write_text(defaults.replace('#include "salus_speed.hpp"','#include "speed_pid.h"'))
    trace=root/'tests/speed_trace.cpp'
    run(['g++','-std=c++17','-DSALUS_LEGACY','-I',stub,'-I',ref,'-I',legacy/'include',legacy/'src/speed_pid.cpp',trace,'-o',tmp/'legacy'])
    run(flags+[root/'components/salus_control/salus_speed.cpp',trace,'-o',tmp/'ported'])
    original=subprocess.check_output([tmp/'legacy'],text=True).splitlines()
    ported=subprocess.check_output([tmp/'ported'],text=True).splitlines()
    assert len(original)==len(ported)==1800
    for i,(a,b) in enumerate(zip(original,ported)):
        aa=list(map(float,a.split()));bb=list(map(float,b.split()))
        assert all(abs(x-y)<=1e-6*max(1,abs(x)) for x,y in zip(aa,bb)),(i,a,b)
    print('1800-step PID differential trace matches classic source')
    constants={m.group(1):m.group(2).strip() for m in re.finditer(r'constexpr\s+\w+\s+((?:PID_|SPEED_PID_|THROTTLE_|BRAKE_|REVERSE_|AS5600_|HALL_|RC_|HAZARD_)\w+)\s*=\s*([^;]+);',(legacy/'src/main.cpp').read_text())}
    stored=json.loads((root/'tests/fixtures/control_defaults.json').read_text())
    assert stored['hall_defaults']=={'active_low':True,'direction_inverted':True,'motor_poles':8,'gear_reduction':10.0,'wheel_diameter_m':.45,'timeout_us':500000}
    assert constants==stored['constants'],'Defaults inventory no longer matches classical source'
    print('Legacy default inventory matches')
