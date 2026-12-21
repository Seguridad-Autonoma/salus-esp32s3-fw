#!/usr/bin/env python3
"""Software-only RC regression against extracted, unchanged legacy policies."""
from pathlib import Path
import subprocess
import tempfile

ROOT=Path(__file__).resolve().parents[1]
LEGACY=ROOT.parent/'ESP32_SALUS'

def function(text, marker):
    start=text.index(marker)
    opening=text.index('{',start)
    depth=1
    end=opening+1
    while depth:
        if text[end]=='{':depth+=1
        elif text[end]=='}':depth-=1
        end+=1
    return text[start:end]

def run(args,**kw):
    result=subprocess.run([str(a) for a in args],**kw)
    if result.returncode and result.stderr:
        print(result.stderr.decode() if isinstance(result.stderr,bytes) else result.stderr)
    result.check_returncode()
    return result

with tempfile.TemporaryDirectory(prefix='salus-rc-') as name:
    tmp=Path(name)
    includes=[ROOT/'components'/p/'include' for p in ('salus_rc','salus_control','salus_sensors')]
    flags=['g++','-std=c++17','-Wall','-Wextra','-Werror','-fsanitize=address,undefined','-g']
    for p in includes:flags+=['-I',p]
    pure=[ROOT/'components/salus_rc/salus_ppm.cpp',ROOT/'components/salus_rc/salus_rc_policy.cpp']
    run(flags+pure+[ROOT/'tests/test_rc.cpp','-o',tmp/'test'])
    run([tmp/'test'])
    run(flags+['-I',ROOT/'tests/stubs/rc']+pure+
        [ROOT/'components/salus_rc/salus_rc_runtime.cpp',ROOT/'tests/test_rc_runtime.cpp','-o',tmp/'runtime'])
    run([tmp/'runtime'])
    quad=(LEGACY/'src/quad_functions.cpp').read_text()
    # Timers use microseconds on both sides; original statements are otherwise
    # unchanged. Overrides/Telnet stay disabled, as intentionally excluded on S3.
    enums='\n'.join(function(quad,m)+';' for m in ('enum class SpeedControlSource','enum class RcDriveInputState'))
    constants=quad[quad.index('constexpr TickType_t kRcSourceDropoutGraceTicks'):quad.index('constexpr TickType_t kDriveDtWarningCooldown')]
    helpers='\n'.join(function(quad,m) for m in ('int updateThrottleFilter','int getFilteredThrottleValue','bool filterHasSamples','bool throttleDataFresh','float mapRcToSpeedTargetMps','float slewValue'))
    helpers=helpers.replace('xTaskGetTickCount()', 'now_')
    # Actual arbitration body: channel switches through offset-update gating.
    begin=quad.index('    if (!rcAuthorityAllowed) {',quad.index('const char* rcPiBlockReason'))
    end=quad.index('    g_rcNeutralOffsetCalAllowUpdate = rcAllowOffsetCalThisCycle;',begin)+len('    g_rcNeutralOffsetCalAllowUpdate = rcAllowOffsetCalThisCycle;')
    arbitration=quad[begin:end]
    # Actual target shaping branch (not a rewritten reference implementation).
    begin=quad.index('        const float rcTargetInstantMps =')
    end=quad.index('        speedTargetRequestedSignedMps = rcTargetSignedMps;',begin)+len('        speedTargetRequestedSignedMps = rcTargetSignedMps;')
    shaping=quad[begin:end]
    reference='''#include "salus_rc.hpp"
#include <math.h>
#include <algorithm>
#include <cstdint>
using namespace salus;
using TickType_t=uint64_t;
#define pdMS_TO_TICKS(x) (uint64_t(x)*1000)
'''+enums+'\n'+constants+'''
class ClassicDrive {
 int g_filteredThrottleValue=0,g_normalizedThrottleValue=0,g_filterOffset=0;
 bool g_filterInitialized=false,g_filterOffsetReady=false,g_rcNeutralOffsetCalEnabled=true,g_rcNeutralOffsetCalAllowUpdate=true;
 uint64_t g_lastThrottleUpdateTick=0,now_=0;
 float maximum_=4.17f;
 struct {int activationThreshold=-15;} g_brakeConfig;
 uint64_t rcLastFreshTick=0,rcNeutralStableSinceTick=0,rcBrakeReleaseReentryHoldUntilTick=0;
 bool rcReverseSwitchActive=false,rcDriveArmed=false,rcSourceLatched=false,lastRcManualBrakeActive=false,speedPidWasActive=false;
 float rcTargetShapedMps=0,rcLastTargetRawMps=0;
 SpeedControlSource lastSpeedControlSource=SpeedControlSource::kNone;
 bool reset_called_=false;
 void speedPidReset(){reset_called_=true;}
 float speedPidGetMaxSpeedMps(){return maximum_;}
'''+helpers+'''
public:
 RcDriveDecision step(const RcInput& rc,bool piFresh,bool piDriveEnabled,bool piEstopActive,uint8_t piBrakePercent,float maximum,uint64_t sampleTick,float dtSeconds){
 now_=sampleTick;maximum_=maximum;reset_called_=false;
 bool rcFresh=rc.valid&&rc.timestamp_us&&sampleTick>=rc.timestamp_us&&sampleTick-rc.timestamp_us<=50000;
 int rawThrottle=rcFresh?rc.throttle:0;
 int rcAuxReverseValue=rcFresh?rc.reverse_switch:0;
 bool rcSafetyLockActive=rcFresh&&rc.safety_switch< -20;
 const int rcValue=updateThrottleFilter(rawThrottle);
 if(rcFresh){g_lastThrottleUpdateTick=rc.timestamp_us;rcLastFreshTick=sampleTick;}
 bool speedTargetOverrideEnabled=false,pwmOverrideEnabled=false;
 bool piBrakeActive=piFresh&&!piEstopActive&&piBrakePercent>0;
 bool piSpeedPidRequested=piFresh&&piDriveEnabled&&!piEstopActive&&!piBrakeActive;
 bool piBlocksRc=piFresh&&(piDriveEnabled||piBrakeActive||piEstopActive);
 bool rcAuthorityAllowed=!rcSafetyLockActive&&!speedTargetOverrideEnabled&&!piBlocksRc;
 int commandValue=0;bool throttleInhibit=false,commandFromPi=false;
'''+arbitration+'''
 float rcTargetRawMpsDebug=0,rcTargetShapedMpsDebug=rcTargetShapedMps,speedTargetRequestedSignedMps=0;
 bool rcReentryHoldBlocksThrottle=false;
 if(speedControlSource==SpeedControlSource::kRcSpeedPid){rcSourceLatched=true;
'''+shaping+'''
 }else rcSourceLatched=false;
 RcDriveDecision d;d.fresh=rcFresh;d.safety_lock=rcSafetyLockActive;d.authority_allowed=rcAuthorityAllowed;d.armed=rcDriveArmed;
 d.reverse_switch=rcReverseSwitchActive;d.reverse_requested=rcReverseRequested;d.requested=speedControlSource==SpeedControlSource::kRcSpeedPid;
 d.using_latch=rcUsingLatchThisCycle;d.manual_brake=rcManualBrakeActive;d.reset_speed=reset_called_;d.reentry_hold=rcReentryHoldBlocksThrottle;
 d.filtered_throttle=g_filteredThrottleValue;d.normalized_throttle=rcValue;d.throttle_offset=g_filterOffset;d.brake_percent=rcBrakePercent;
 d.raw_target_mps=rcTargetRawMpsDebug;d.shaped_target_mps=d.requested?rcTargetShapedMps:0;d.signed_target_mps=speedTargetRequestedSignedMps;
 lastSpeedControlSource=speedControlSource;return d;
 }
};
'''
    pid=(LEGACY/'src/pid.cpp').read_text()
    a=pid.index('    if (!rcWasFresh && rcFresh) {')
    b=pid.index('    PiCommsRxSnapshot piSnapshot{};',a)
    neutral=pid[a:b]
    reference += """
struct String {template<class T>String(T){};template<class T>String& operator+=(T){return *this;}};
inline void broadcastIf(bool,const String&){}
class ClassicSteering {
 bool rcWasFresh=false,rcNeutralCaptureActive=false;
 uint64_t rcNeutralCaptureStartTick=0;
 int rcNeutralSampleSum=0,rcNeutralSampleCount=0,rcSteeringNeutralOffset=0;
 static constexpr uint64_t kRcNeutralCaptureWindow=pdMS_TO_TICKS(800);
 static constexpr int kRcNeutralCaptureMaxAbsCommand=30,kRcNeutralCaptureMinSamples=8;
public:
 RcSteeringDecision step(const RcInput& rc,uint64_t nowTicks){
 bool rcFresh=rc.valid&&rc.timestamp_us&&nowTicks>=rc.timestamp_us&&nowTicks-rc.timestamp_us<=50000;
 int rcValue=rcFresh?rc.steer:0,rcSteeringCorrected=rcValue;bool rcNeutralCaptureHoldActive=false;
"""+neutral+"""
 return RcSteeringDecision{rcSteeringCorrected,rcSteeringNeutralOffset,rcFresh,rcNeutralCaptureHoldActive};
 }
};
"""
    (tmp/'classic_rc_reference.hpp').write_text(reference)
    # Reference intentionally retains locals from legacy logging/diagnostics.
    ref_flags=[f for f in flags if f!='-Werror']
    run(ref_flags+['-DSALUS_RC_REFERENCE','-I',tmp,ROOT/'tests/rc_trace.cpp','-o',tmp/'reference'],stderr=subprocess.PIPE)
    run(flags+pure+[ROOT/'tests/rc_trace.cpp','-o',tmp/'ported'])
    expected=subprocess.check_output([tmp/'reference'],text=True).splitlines()
    actual=subprocess.check_output([tmp/'ported'],text=True).splitlines()
    assert len(expected)==len(actual)==800
    for i,(a,b) in enumerate(zip(expected,actual)):
        aa=list(map(float,a.split()));bb=list(map(float,b.split()))
        assert len(aa)==len(bb) and all(abs(x-y)<1e-5 for x,y in zip(aa,bb)),(i,a,b)
    print('800-step RC drive differential trace matches classic statements')
    run(ref_flags+['-DSALUS_RC_REFERENCE','-I',tmp,ROOT/'tests/rc_steering_trace.cpp','-o',tmp/'steer_reference'],stderr=subprocess.PIPE)
    run(flags+pure+[ROOT/'tests/rc_steering_trace.cpp','-o',tmp/'steer_ported'])
    assert subprocess.check_output([tmp/'steer_reference'])==subprocess.check_output([tmp/'steer_ported'])
    print('600-step steering neutral/reconnect differential trace matches classic statements')
    # Decoder parser and pulse mapping: compile the original functions directly.
    fs=(LEGACY/'src/fs_ia6.cpp').read_text()
    constants=fs[fs.index('constexpr uint32_t kMinPulseUs'):fs.index('struct RcConsumerRegistry')]
    constants=constants[:constants.index('constexpr TickType_t kRmtStallRestartTicks')]
    constants=constants.replace('constexpr rmt_channel_t kRcRmtChannel = RMT_CHANNEL_0;','')
    parser='\n'.join(function(fs,m) for m in ('int clampToRange','int pulseWidthToRange','bool isMarkerSegment','ParsedPpmFrame parsePpmWithMarkerLevel'))
    prefix='''#include "salus_rc.hpp"
#include <algorithm>
#include <array>
#include <cstdio>
using namespace salus;
using rmt_item32_t=PpmSymbol;using ParsedPpmFrame=PpmFrame;
long map(long x,long a,long b,long c,long d){return (x-a)*(d-c)/(b-a)+c;}
'''
    body='''
int main(){
 for(int marker=0;marker<2;++marker)for(int channels=0;channels<=12;++channels){
  PpmSymbol b[16]{};b[0]={300,3200,(uint8_t)marker,(uint8_t)(1-marker)};
  for(int j=0;j<channels;++j)b[j+1]={300,(uint16_t)(650+(j*101)%1100),(uint8_t)marker,(uint8_t)(1-marker)};
  b[channels+1]={300,0,(uint8_t)marker,(uint8_t)(1-marker)};
  auto a=parsePpmWithMarkerLevel(b,channels+2,marker),p=parsePpm(b,channels+2,marker);
  if(a.valid!=p.valid||a.channelCount!=p.channelCount||a.channels!=p.channels)return 1;
 }
 for(unsigned p=0;p<3000;++p)if(pulseWidthToRange(p,-100,100)!=ppmToPercent(p))return 2;
 puts("Legacy PPM parser (both polarities, 0..12 channels) and 3000 pulse mappings match");
}
'''
    (tmp/'parser.cpp').write_text(prefix+constants+parser+body)
    run(ref_flags+[ROOT/'components/salus_rc/salus_ppm.cpp',tmp/'parser.cpp','-o',tmp/'parser'],stderr=subprocess.PIPE)
    run([tmp/'parser'])
