#pragma once
#include <cstdint>
namespace salus {
enum class SpeedPidMode : uint8_t {
  kNormal = 0,
  kOverspeed,
  kStallAssist,
  kStallLockout,
  kFailsafe,
};

struct SpeedPidTunings {
  float kp;
  float ki;
  float kd;
};

struct SpeedPidConfig {
  float maxSpeedMps;
  float maxSetpointRateMps2;
  float integralLimit;
  float deadbandMps;
  float minThrottlePercent;
  float throttleSlewUpPctPerSec;
  float throttleSlewDownPctPerSec;
  float minThrottleAssistMaxSpeedMps;
  uint16_t launchAssistWindowMs;
  bool throttleBaseEnable;
  float throttleBaseAtZeroMpsPercent;
  float throttleBaseAtMaxSpeedPercent;
  float throttleBasePidDeltaUpMaxPercent;
  float throttleBasePidDeltaDownMaxPercent;
  float throttleBaseActivationMinMps;
  uint16_t feedbackLaunchGraceMs;
  float stallAssistThrottlePercent;
  uint16_t stallAssistWindowMs;
  float integratorUnwindGain;
  float derivativeFilterHz;
  float overspeedBrakeMaxPercent;
  float overspeedReleaseHysteresisMps;
  float overspeedBrakeSlewUpPctPerSec;
  float overspeedBrakeSlewDownPctPerSec;
  uint16_t overspeedBrakeHoldMs;
  float overspeedBrakeDeadbandPercent;
};

struct SpeedPidControlOutput {
  float throttlePercent;
  float brakePercent;
  float targetRampedMps;
  float measuredRawMps;
  float measuredFilteredMps;
  float errorMps;
  float pTerm;
  float iTerm;
  float dTerm;
  float pidUnsatOutput;
  float pidSatOutput;
  float throttleBasePercent;
  float throttlePidDeltaPercent;
  float throttleCmdPreSlewPercent;
  bool throttleBaseActive;
  float throttleCmdRawPercent;
  float throttleCmdFilteredPercent;
  float overspeedErrorMps;
  float overspeedBrakeRawPercent;
  float overspeedBrakeFilteredPercent;
  bool throttleSaturated;
  bool integratorClamped;
  bool launchAssistActive;
  uint16_t launchAssistRemainingMs;
  bool stallAssistActive;
  bool stallLockoutActive;
  uint16_t stallAssistRemainingMs;
  bool overspeedHoldActive;
  uint16_t overspeedHoldRemainingMs;
  bool feedbackOk;
  bool failsafeActive;
  bool overspeedActive;
  SpeedPidMode mode;
};

struct SpeedPidRuntimeSnapshot {
  bool initialized;
  bool enabled;
  bool feedbackOk;
  bool failsafeActive;
  bool overspeedActive;
  SpeedPidMode mode;
  float targetRawMps;
  float targetRampedMps;
  float measuredMps;
  float measuredFilteredMps;
  float errorMps;
  float pTerm;
  float iTerm;
  float dTerm;
  float pidUnsatOutput;
  float pidSatOutput;
  float throttleBasePercent;
  float throttlePidDeltaPercent;
  float throttleCmdPreSlewPercent;
  bool throttleBaseActive;
  float overspeedErrorMps;
  float throttleCmdPercent;
  float throttleCmdRawPercent;
  float throttleCmdFilteredPercent;
  float brakeCmdPercent;
  float overspeedBrakeRawPercent;
  float overspeedBrakeFilteredPercent;
  bool throttleSaturated;
  bool integratorClamped;
  bool launchAssistActive;
  uint16_t launchAssistRemainingMs;
  bool stallAssistActive;
  bool stallLockoutActive;
  uint16_t stallAssistRemainingMs;
  bool overspeedHoldActive;
  uint16_t overspeedHoldRemainingMs;
  SpeedPidTunings tunings;
  SpeedPidConfig config;
};

struct SpeedPidState {
  bool initialized = false;
  bool enabled = true;

  SpeedPidTunings tunings{};
  SpeedPidConfig config{};

  SpeedPidTunings defaultTunings{};
  SpeedPidConfig defaultConfig{};

  float integralTerm = 0.0f;
  float prevError = 0.0f;
  bool firstRun = true;

  SpeedPidMode mode = SpeedPidMode::kNormal;
  bool feedbackOk = false;
  bool failsafeActive = false;
  bool overspeedActive = false;
  float targetRawMps = 0.0f;
  float targetRampedMps = 0.0f;
  float measuredMps = 0.0f;
  float measuredFilteredMps = 0.0f;
  float errorMps = 0.0f;
  float pTerm = 0.0f;
  float iTerm = 0.0f;
  float dTerm = 0.0f;
  float pidUnsatOutput = 0.0f;
  float pidSatOutput = 0.0f;
  float throttleBasePercent = 0.0f;
  float throttlePidDeltaPercent = 0.0f;
  float throttleCmdPreSlewPercent = 0.0f;
  bool throttleBaseActive = false;
  float throttleCmdRawPercent = 0.0f;
  float throttleCmdFilteredPercent = 0.0f;
  float overspeedErrorMps = 0.0f;
  float throttleCmdPercent = 0.0f;
  float brakeCmdPercent = 0.0f;
  float overspeedBrakeRawPercent = 0.0f;
  float overspeedBrakeFilteredPercent = 0.0f;
  bool throttleSaturated = false;
  bool integratorClamped = false;
  bool launchAssistActive = false;
  bool stallAssistActive = false;
  bool stallLockoutActive = false;
  bool controlActive = false;
  float launchAssistRemainingSec = 0.0f;
  float feedbackLaunchGraceRemainingSec = 0.0f;
  float stallAssistRemainingSec = 0.0f;
  float overspeedHoldRemainingSec = 0.0f;
  float prevMeasuredMpsForDerivative = 0.0f;
  float derivativeFiltered = 0.0f;
  bool derivativePrimed = false;
  bool measuredFilterPrimed = false;
};
class SpeedController {
public:
  bool init(const SpeedPidTunings &, const SpeedPidConfig &);
  static bool valid(const SpeedPidTunings &, const SpeedPidConfig &);
  void reset();
  bool compute(float targetRawMps, float measuredMps, bool feedbackOk,
               bool stallCandidate, float dtSeconds,
               SpeedPidControlOutput &output,
               float antiWindupUnwindScale = 1.0f);
  const SpeedPidState &state() const { return state_; }

private:
  void resetTerms();
  SpeedPidState state_{};
};
} // namespace salus
