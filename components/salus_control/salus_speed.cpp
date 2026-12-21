// Adapted from ESP32_SALUS@037c1ed speed_pid.cpp; algorithm preserved.
// Single-owner instance: no global state, Arduino, persistence or clocks here.
#include "salus_speed.hpp"
#include <math.h>
namespace salus {
namespace {
constexpr float kOutputMinPercent = 0.0f;
constexpr float kOutputMaxPercent = 100.0f;

constexpr float kMinKp = 0.0f;
constexpr float kMaxKp = 500.0f;
constexpr float kMinKi = 0.0f;
constexpr float kMaxKi = 500.0f;
constexpr float kMinKd = 0.0f;
constexpr float kMaxKd = 500.0f;

constexpr float kMinMaxSpeedMps = 0.1f;
constexpr float kMaxMaxSpeedMps = 4.17f;
constexpr float kMinRampMps2 = 0.01f;
constexpr float kMaxRampMps2 = 50.0f;
constexpr float kMinIntegralLimit = 0.0f;
constexpr float kMaxIntegralLimit = 2000.0f;
constexpr float kMinDeadbandMps = 0.0f;
constexpr float kMaxDeadbandMps = 5.0f;
constexpr float kMinMinThrottlePercent = 0.0f;
constexpr float kMaxMinThrottlePercent = 100.0f;
constexpr float kMinThrottleSlewPctPerSec = 0.1f;
constexpr float kMaxThrottleSlewPctPerSec = 1000.0f;
constexpr float kMinLaunchAssistMaxSpeedMps = 0.0f;
constexpr float kMaxLaunchAssistMaxSpeedMps = kMaxMaxSpeedMps;
constexpr uint16_t kMinLaunchAssistWindowMs = 0u;
constexpr uint16_t kMaxLaunchAssistWindowMs = 10000u;
constexpr float kMinThrottleBasePercent = 0.0f;
constexpr float kMaxThrottleBasePercent = 100.0f;
constexpr float kMinThrottleBaseActivationMps = 0.0f;
constexpr float kMaxThrottleBaseActivationMps = kMaxMaxSpeedMps;
constexpr float kMinThrottleBaseDeltaMaxPercent = 0.0f;
constexpr float kMaxThrottleBaseDeltaMaxPercent = 100.0f;
constexpr uint16_t kMinFeedbackLaunchGraceMs = 0u;
constexpr uint16_t kMaxFeedbackLaunchGraceMs = 5000u;
constexpr float kMinStallAssistThrottlePercent = 0.0f;
constexpr float kMaxStallAssistThrottlePercent = 100.0f;
constexpr uint16_t kMinStallAssistWindowMs = 0u;
constexpr uint16_t kMaxStallAssistWindowMs = 5000u;
constexpr float kMinIntegratorUnwindGain = 0.0f;
constexpr float kMaxIntegratorUnwindGain = 10.0f;
constexpr float kMinDerivativeFilterHz = 0.1f;
constexpr float kMaxDerivativeFilterHz = 100.0f;
constexpr float kMinOverspeedBrakeCapPercent = 0.0f;
constexpr float kMaxOverspeedBrakeCapPercent = 100.0f;
constexpr float kMinOverspeedHysteresisMps = 0.0f;
constexpr float kMaxOverspeedHysteresisMps = 5.0f;
constexpr float kMinOverspeedBrakeSlewPctPerSec = 0.1f;
constexpr float kMaxOverspeedBrakeSlewPctPerSec = 1000.0f;
constexpr uint16_t kMinOverspeedBrakeHoldMs = 0u;
constexpr uint16_t kMaxOverspeedBrakeHoldMs = 5000u;
constexpr float kMinOverspeedBrakeDeadbandPercent = 0.0f;
constexpr float kMaxOverspeedBrakeDeadbandPercent = 100.0f;
constexpr float kBrakeThrottleInhibitThresholdPercent = 0.5f;
// Filtro liviano para velocidad usada por el control (no modifica Hall raw).
// Objetivo: amortiguar picos espurios sin introducir retardo fuerte.
constexpr float kMeasuredSpeedFilterTauSec = 0.045f; // EMA corta (~45 ms)
constexpr float kMeasuredSpeedFilterMaxDeltaMpsPerSec =
    20.0f; // limitador de salto

inline float clampf(float value, float minValue, float maxValue) {
  if (value < minValue) {
    return minValue;
  }
  if (value > maxValue) {
    return maxValue;
  }
  return value;
}

bool isFiniteInRange(float value, float minValue, float maxValue) {
  if (!isfinite(value)) {
    return false;
  }
  return value >= minValue && value <= maxValue;
}

bool validateTunings(const SpeedPidTunings &tunings) {
  return isFiniteInRange(tunings.kp, kMinKp, kMaxKp) &&
         isFiniteInRange(tunings.ki, kMinKi, kMaxKi) &&
         isFiniteInRange(tunings.kd, kMinKd, kMaxKd);
}

bool validateConfig(const SpeedPidConfig &config) {
  if (!isFiniteInRange(config.maxSpeedMps, kMinMaxSpeedMps, kMaxMaxSpeedMps)) {
    return false;
  }
  if (!isFiniteInRange(config.maxSetpointRateMps2, kMinRampMps2,
                       kMaxRampMps2)) {
    return false;
  }
  if (!isFiniteInRange(config.integralLimit, kMinIntegralLimit,
                       kMaxIntegralLimit)) {
    return false;
  }
  if (!isFiniteInRange(config.deadbandMps, kMinDeadbandMps, kMaxDeadbandMps)) {
    return false;
  }
  if (!isFiniteInRange(config.minThrottlePercent, kMinMinThrottlePercent,
                       kMaxMinThrottlePercent)) {
    return false;
  }
  if (!isFiniteInRange(config.throttleSlewUpPctPerSec,
                       kMinThrottleSlewPctPerSec, kMaxThrottleSlewPctPerSec)) {
    return false;
  }
  if (!isFiniteInRange(config.throttleSlewDownPctPerSec,
                       kMinThrottleSlewPctPerSec, kMaxThrottleSlewPctPerSec)) {
    return false;
  }
  if (!isFiniteInRange(config.minThrottleAssistMaxSpeedMps,
                       kMinLaunchAssistMaxSpeedMps,
                       kMaxLaunchAssistMaxSpeedMps)) {
    return false;
  }
  if (config.launchAssistWindowMs < kMinLaunchAssistWindowMs ||
      config.launchAssistWindowMs > kMaxLaunchAssistWindowMs) {
    return false;
  }
  if (!isFiniteInRange(config.throttleBaseAtZeroMpsPercent,
                       kMinThrottleBasePercent, kMaxThrottleBasePercent)) {
    return false;
  }
  if (!isFiniteInRange(config.throttleBaseAtMaxSpeedPercent,
                       kMinThrottleBasePercent, kMaxThrottleBasePercent)) {
    return false;
  }
  if (!isFiniteInRange(config.throttleBasePidDeltaUpMaxPercent,
                       kMinThrottleBaseDeltaMaxPercent,
                       kMaxThrottleBaseDeltaMaxPercent)) {
    return false;
  }
  if (!isFiniteInRange(config.throttleBasePidDeltaDownMaxPercent,
                       kMinThrottleBaseDeltaMaxPercent,
                       kMaxThrottleBaseDeltaMaxPercent)) {
    return false;
  }
  if (!isFiniteInRange(config.throttleBaseActivationMinMps,
                       kMinThrottleBaseActivationMps,
                       kMaxThrottleBaseActivationMps)) {
    return false;
  }
  if (config.feedbackLaunchGraceMs < kMinFeedbackLaunchGraceMs ||
      config.feedbackLaunchGraceMs > kMaxFeedbackLaunchGraceMs) {
    return false;
  }
  if (!isFiniteInRange(config.stallAssistThrottlePercent,
                       kMinStallAssistThrottlePercent,
                       kMaxStallAssistThrottlePercent)) {
    return false;
  }
  if (config.stallAssistWindowMs < kMinStallAssistWindowMs ||
      config.stallAssistWindowMs > kMaxStallAssistWindowMs) {
    return false;
  }
  if (!isFiniteInRange(config.integratorUnwindGain, kMinIntegratorUnwindGain,
                       kMaxIntegratorUnwindGain)) {
    return false;
  }
  if (!isFiniteInRange(config.derivativeFilterHz, kMinDerivativeFilterHz,
                       kMaxDerivativeFilterHz)) {
    return false;
  }
  if (!isFiniteInRange(config.overspeedBrakeMaxPercent,
                       kMinOverspeedBrakeCapPercent,
                       kMaxOverspeedBrakeCapPercent)) {
    return false;
  }
  if (!isFiniteInRange(config.overspeedReleaseHysteresisMps,
                       kMinOverspeedHysteresisMps,
                       kMaxOverspeedHysteresisMps)) {
    return false;
  }
  if (!isFiniteInRange(config.overspeedBrakeSlewUpPctPerSec,
                       kMinOverspeedBrakeSlewPctPerSec,
                       kMaxOverspeedBrakeSlewPctPerSec)) {
    return false;
  }
  if (!isFiniteInRange(config.overspeedBrakeSlewDownPctPerSec,
                       kMinOverspeedBrakeSlewPctPerSec,
                       kMaxOverspeedBrakeSlewPctPerSec)) {
    return false;
  }
  if (config.overspeedBrakeHoldMs < kMinOverspeedBrakeHoldMs ||
      config.overspeedBrakeHoldMs > kMaxOverspeedBrakeHoldMs) {
    return false;
  }
  if (!isFiniteInRange(config.overspeedBrakeDeadbandPercent,
                       kMinOverspeedBrakeDeadbandPercent,
                       kMaxOverspeedBrakeDeadbandPercent)) {
    return false;
  }
  return true;
}
} // namespace

bool SpeedController::valid(const SpeedPidTunings &t, const SpeedPidConfig &c) {
  return validateTunings(t) && validateConfig(c);
}
bool SpeedController::init(const SpeedPidTunings &t, const SpeedPidConfig &c) {
  if (!valid(t, c))
    return false;
  state_ = {};
  state_.tunings = state_.defaultTunings = t;
  state_.config = state_.defaultConfig = c;
  state_.initialized = state_.enabled = true;
  reset();
  return true;
}
void SpeedController::resetTerms() {
  state_.integralTerm = 0.0f;
  state_.prevError = 0.0f;
  state_.firstRun = true;
  state_.prevMeasuredMpsForDerivative = 0.0f;
  state_.derivativeFiltered = 0.0f;
  state_.derivativePrimed = false;
  state_.measuredFilterPrimed = false;
}

void SpeedController::reset() {
  resetTerms();
  state_.mode = SpeedPidMode::kNormal;
  state_.feedbackOk = false;
  state_.failsafeActive = false;
  state_.overspeedActive = false;
  state_.targetRawMps = 0.0f;
  state_.targetRampedMps = 0.0f;
  state_.measuredMps = 0.0f;
  state_.measuredFilteredMps = 0.0f;
  state_.errorMps = 0.0f;
  state_.pTerm = 0.0f;
  state_.iTerm = 0.0f;
  state_.dTerm = 0.0f;
  state_.pidUnsatOutput = 0.0f;
  state_.pidSatOutput = 0.0f;
  state_.throttleBasePercent = 0.0f;
  state_.throttlePidDeltaPercent = 0.0f;
  state_.throttleCmdPreSlewPercent = 0.0f;
  state_.throttleBaseActive = false;
  state_.throttleCmdRawPercent = 0.0f;
  state_.throttleCmdFilteredPercent = 0.0f;
  state_.overspeedErrorMps = 0.0f;
  state_.throttleCmdPercent = 0.0f;
  state_.brakeCmdPercent = 0.0f;
  state_.overspeedBrakeRawPercent = 0.0f;
  state_.overspeedBrakeFilteredPercent = 0.0f;
  state_.throttleSaturated = false;
  state_.integratorClamped = false;
  state_.launchAssistActive = false;
  state_.stallAssistActive = false;
  state_.stallLockoutActive = false;
  state_.controlActive = false;
  state_.launchAssistRemainingSec = 0.0f;
  state_.feedbackLaunchGraceRemainingSec = 0.0f;
  state_.stallAssistRemainingSec = 0.0f;
  state_.overspeedHoldRemainingSec = 0.0f;
}

bool SpeedController::compute(float targetRawMps, float measuredMps,
                              bool feedbackOk, bool stallCandidate,
                              float dtSeconds, SpeedPidControlOutput &output,
                              float antiWindupUnwindScale) {
  output = {};
  output.mode = SpeedPidMode::kFailsafe;

  SpeedPidTunings tunings{};
  SpeedPidConfig config{};
  float prevTargetRampedMps = 0.0f;
  float prevIntegral = 0.0f;
  float prevError = 0.0f;
  bool prevFirstRun = true;
  SpeedPidMode prevMode = SpeedPidMode::kNormal;
  float prevBrakeFilteredPercent = 0.0f;
  float prevOverspeedHoldRemainingSec = 0.0f;
  float prevThrottleFilteredPercent = 0.0f;
  bool prevControlActive = false;
  float prevLaunchAssistRemainingSec = 0.0f;
  float prevFeedbackLaunchGraceRemainingSec = 0.0f;
  float prevStallAssistRemainingSec = 0.0f;
  float prevMeasuredForDerivative = 0.0f;
  float prevDerivativeFiltered = 0.0f;
  bool prevDerivativePrimed = false;
  float prevMeasuredFilteredMps = 0.0f;
  bool prevMeasuredFilterPrimed = false;
  if (!state_.initialized || !state_.enabled) {
    return false;
  }
  tunings = state_.tunings;
  config = state_.config;
  prevTargetRampedMps = state_.targetRampedMps;
  prevIntegral = state_.integralTerm;
  prevError = state_.prevError;
  prevFirstRun = state_.firstRun;
  prevMode = state_.mode;
  prevBrakeFilteredPercent = state_.overspeedBrakeFilteredPercent;
  prevOverspeedHoldRemainingSec = state_.overspeedHoldRemainingSec;
  prevThrottleFilteredPercent = state_.throttleCmdFilteredPercent;
  prevControlActive = state_.controlActive;
  prevLaunchAssistRemainingSec = state_.launchAssistRemainingSec;
  prevFeedbackLaunchGraceRemainingSec = state_.feedbackLaunchGraceRemainingSec;
  prevStallAssistRemainingSec = state_.stallAssistRemainingSec;
  prevMeasuredForDerivative = state_.prevMeasuredMpsForDerivative;
  prevDerivativeFiltered = state_.derivativeFiltered;
  prevDerivativePrimed = state_.derivativePrimed;
  prevMeasuredFilteredMps = state_.measuredFilteredMps;
  prevMeasuredFilterPrimed = state_.measuredFilterPrimed;

  if (!isfinite(dtSeconds) || dtSeconds <= 0.0f || dtSeconds > 1.0f) {
    dtSeconds = 0.03f;
  }
  if (!isfinite(antiWindupUnwindScale) || antiWindupUnwindScale < 1.0f) {
    antiWindupUnwindScale = 1.0f;
  } else if (antiWindupUnwindScale > 10.0f) {
    antiWindupUnwindScale = 10.0f;
  }

  const float maxSpeed = config.maxSpeedMps;
  targetRawMps =
      isfinite(targetRawMps) ? clampf(targetRawMps, 0.0f, maxSpeed) : 0.0f;
  measuredMps =
      isfinite(measuredMps) ? clampf(measuredMps, 0.0f, maxSpeed) : 0.0f;
  const float measuredRawMps = measuredMps;

  const bool requestActiveNow = targetRawMps > 0.05f;
  float targetRampedMps = prevTargetRampedMps;
  if (!requestActiveNow) {
    // Con consigna en cero, evitar cola de rampa que puede sostener throttle
    // residual.
    targetRampedMps = 0.0f;
  } else {
    const float maxStep = config.maxSetpointRateMps2 * dtSeconds;
    const float targetDelta = targetRawMps - targetRampedMps;
    if (maxStep > 0.0f) {
      targetRampedMps += clampf(targetDelta, -maxStep, maxStep);
    } else {
      targetRampedMps = targetRawMps;
    }
    targetRampedMps = clampf(targetRampedMps, 0.0f, maxSpeed);
  }

  float integral = prevIntegral;
  float pidPrevError = prevError;
  bool firstRun = prevFirstRun;
  float derivativeFiltered = prevDerivativeFiltered;
  float measuredForDerivative = prevMeasuredForDerivative;
  bool derivativePrimed = prevDerivativePrimed;
  float measuredFilteredMps = prevMeasuredFilteredMps;
  bool measuredFilterPrimed = prevMeasuredFilterPrimed;
  float launchAssistRemainingSec = prevLaunchAssistRemainingSec;
  float feedbackLaunchGraceRemainingSec = prevFeedbackLaunchGraceRemainingSec;
  float stallAssistRemainingSec = prevStallAssistRemainingSec;
  bool controlActive = prevControlActive;

  float throttleRawPercent = 0.0f;
  float throttleFilteredPercent = prevThrottleFilteredPercent;
  float throttlePercent = 0.0f;
  float brakePercent = 0.0f;
  float overspeedBrakeRawPercent = 0.0f;
  float overspeedBrakeFilteredPercent = prevBrakeFilteredPercent;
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
  float overspeedErrorMps = 0.0f;
  bool throttleSaturated = false;
  bool integratorClamped = false;
  bool launchAssistActive = false;
  SpeedPidMode mode = prevMode;
  float overspeedHoldRemainingSec = (prevOverspeedHoldRemainingSec > 0.0f)
                                        ? prevOverspeedHoldRemainingSec
                                        : 0.0f;
  const float overspeedHoldConfigSec =
      static_cast<float>(config.overspeedBrakeHoldMs) * 0.001f;
  const float launchAssistWindowSec =
      static_cast<float>(config.launchAssistWindowMs) * 0.001f;
  const float feedbackLaunchGraceSec =
      static_cast<float>(config.feedbackLaunchGraceMs) * 0.001f;
  const float stallAssistWindowSec =
      static_cast<float>(config.stallAssistWindowMs) * 0.001f;
  // Filtro de medicion: limitador de salto + EMA corta.
  // Mantiene el dato raw para logs/diagnostico; el control usa el filtrado.
  if (!measuredFilterPrimed || !isfinite(measuredFilteredMps)) {
    measuredFilteredMps = measuredRawMps;
    measuredFilterPrimed = true;
  } else {
    const float maxStepMps = kMeasuredSpeedFilterMaxDeltaMpsPerSec * dtSeconds;
    const float limitedInput =
        measuredFilteredMps +
        clampf(measuredRawMps - measuredFilteredMps, -maxStepMps, maxStepMps);
    const float tauSec = (kMeasuredSpeedFilterTauSec > 0.0f)
                             ? kMeasuredSpeedFilterTauSec
                             : 0.001f;
    const float alpha = clampf(dtSeconds / (tauSec + dtSeconds), 0.02f, 1.0f);
    measuredFilteredMps += alpha * (limitedInput - measuredFilteredMps);
    measuredFilteredMps = clampf(measuredFilteredMps, 0.0f, maxSpeed);
  }

  if (requestActiveNow && !controlActive) {
    launchAssistRemainingSec = launchAssistWindowSec;
    feedbackLaunchGraceRemainingSec = feedbackLaunchGraceSec;
    controlActive = true;
  } else if (!requestActiveNow) {
    launchAssistRemainingSec = 0.0f;
    feedbackLaunchGraceRemainingSec = 0.0f;
    stallAssistRemainingSec = 0.0f;
    controlActive = false;
    // En reposo de consigna, limpiar memoria del controlador para evitar
    // residuo al frenar.
    integral = 0.0f;
    pidPrevError = 0.0f;
    firstRun = true;
    derivativeFiltered = 0.0f;
    measuredForDerivative = measuredFilteredMps;
    derivativePrimed = false;
  }

  bool stallAssistActive = false;
  bool stallLockoutActive = false;
  if (requestActiveNow && prevMode == SpeedPidMode::kStallLockout) {
    stallLockoutActive = true;
  } else if (requestActiveNow && !feedbackOk && stallCandidate &&
             feedbackLaunchGraceRemainingSec <= 0.0f) {
    if (prevMode != SpeedPidMode::kStallAssist) {
      stallAssistRemainingSec = stallAssistWindowSec;
    }
    if (stallAssistRemainingSec > 0.0f &&
        config.stallAssistThrottlePercent > 0.0f) {
      stallAssistActive = true;
      stallAssistRemainingSec -= dtSeconds;
      if (stallAssistRemainingSec < 0.0f) {
        stallAssistRemainingSec = 0.0f;
      }
    } else {
      stallLockoutActive = true;
    }
  } else if (feedbackOk) {
    stallAssistRemainingSec = 0.0f;
  }

  const bool feedbackGraceActive = ((!feedbackOk) && requestActiveNow &&
                                    (feedbackLaunchGraceRemainingSec > 0.0f)) ||
                                   stallAssistActive;

  if (stallLockoutActive) {
    mode = SpeedPidMode::kStallLockout;
    targetRampedMps = 0.0f;
    integral = 0.0f;
    pidPrevError = 0.0f;
    firstRun = true;
    overspeedBrakeRawPercent = 0.0f;
    overspeedBrakeFilteredPercent = 0.0f;
    overspeedHoldRemainingSec = 0.0f;
    pTerm = 0.0f;
    iTerm = 0.0f;
    dTerm = 0.0f;
    pidUnsatOutput = 0.0f;
    pidSatOutput = 0.0f;
    throttleRawPercent = 0.0f;
    throttleFilteredPercent = 0.0f;
    launchAssistRemainingSec = 0.0f;
    feedbackLaunchGraceRemainingSec = 0.0f;
    controlActive = false;
    derivativeFiltered = 0.0f;
    measuredForDerivative = measuredFilteredMps;
    derivativePrimed = false;
  } else if (!feedbackOk && !feedbackGraceActive) {
    mode = SpeedPidMode::kFailsafe;
    targetRampedMps = 0.0f;
    integral = 0.0f;
    pidPrevError = 0.0f;
    firstRun = true;
    overspeedBrakeRawPercent = 0.0f;
    overspeedBrakeFilteredPercent = 0.0f;
    overspeedHoldRemainingSec = 0.0f;
    pTerm = 0.0f;
    iTerm = 0.0f;
    dTerm = 0.0f;
    pidUnsatOutput = 0.0f;
    pidSatOutput = 0.0f;
    throttleRawPercent = 0.0f;
    throttleFilteredPercent = 0.0f;
    launchAssistRemainingSec = 0.0f;
    feedbackLaunchGraceRemainingSec = 0.0f;
    controlActive = false;
    derivativeFiltered = 0.0f;
    measuredForDerivative = measuredFilteredMps;
    derivativePrimed = false;
  } else {
    const bool overspeedEntry = measuredFilteredMps > targetRampedMps;
    const bool overspeedExitByHysteresis =
        measuredFilteredMps <=
        (targetRampedMps + config.overspeedReleaseHysteresisMps);

    if (stallAssistActive) {
      mode = SpeedPidMode::kStallAssist;
      overspeedHoldRemainingSec = 0.0f;
    } else if (prevMode == SpeedPidMode::kOverspeed) {
      if (overspeedHoldRemainingSec > 0.0f) {
        overspeedHoldRemainingSec -= dtSeconds;
        if (overspeedHoldRemainingSec < 0.0f) {
          overspeedHoldRemainingSec = 0.0f;
        }
      }
      mode = (overspeedExitByHysteresis && overspeedHoldRemainingSec <= 0.0f)
                 ? SpeedPidMode::kNormal
                 : SpeedPidMode::kOverspeed;
    } else if (overspeedEntry) {
      mode = SpeedPidMode::kOverspeed;
      overspeedHoldRemainingSec = overspeedHoldConfigSec;
    } else {
      mode = SpeedPidMode::kNormal;
      overspeedHoldRemainingSec = 0.0f;
    }

    if (mode != prevMode) {
      integral = 0.0f;
      pidPrevError = 0.0f;
      firstRun = true;
      derivativeFiltered = 0.0f;
      measuredForDerivative = measuredFilteredMps;
      derivativePrimed = false;
      if (mode != SpeedPidMode::kNormal && mode != SpeedPidMode::kStallAssist) {
        launchAssistRemainingSec = 0.0f;
        controlActive = false;
      }
    }

    if (mode == SpeedPidMode::kOverspeed) {
      if (prevMode != SpeedPidMode::kOverspeed) {
        overspeedHoldRemainingSec = overspeedHoldConfigSec;
      }
      overspeedErrorMps = measuredFilteredMps - targetRampedMps;
      if (overspeedErrorMps < 0.0f) {
        overspeedErrorMps = 0.0f;
      }
      const float brakeLinear =
          (overspeedErrorMps * 100.0f) / ((maxSpeed > 0.1f) ? maxSpeed : 0.1f);
      overspeedBrakeRawPercent =
          clampf(brakeLinear, 0.0f, config.overspeedBrakeMaxPercent);
      if (overspeedBrakeRawPercent < config.overspeedBrakeDeadbandPercent) {
        overspeedBrakeRawPercent = 0.0f;
      }
      throttleRawPercent = 0.0f;
      throttleBasePercent = 0.0f;
      throttlePidDeltaPercent = 0.0f;
      throttleCmdPreSlewPercent = 0.0f;
      throttleBaseActive = false;
      errorMps = targetRampedMps - measuredFilteredMps;
      pTerm = 0.0f;
      iTerm = 0.0f;
      dTerm = 0.0f;
      pidUnsatOutput = 0.0f;
      pidSatOutput = 0.0f;
      throttleSaturated = false;
      integratorClamped = true;
      launchAssistActive = false;
      launchAssistRemainingSec = 0.0f;
      controlActive = false;
    } else {
      overspeedBrakeRawPercent = 0.0f;
      overspeedHoldRemainingSec = 0.0f;
      errorMps = targetRampedMps - measuredFilteredMps;
      if (fabsf(errorMps) < config.deadbandMps) {
        errorMps = 0.0f;
      }

      float dMeas = 0.0f;
      if (derivativePrimed && dtSeconds > 0.0f) {
        dMeas = (measuredFilteredMps - measuredForDerivative) / dtSeconds;
      }
      measuredForDerivative = measuredFilteredMps;
      derivativePrimed = true;

      const float cutoffHz =
          (config.derivativeFilterHz > 0.0f) ? config.derivativeFilterHz : 0.0f;
      if (cutoffHz > 0.0f) {
        const float rc = 1.0f / (2.0f * 3.14159265359f * cutoffHz);
        const float alpha = dtSeconds / (rc + dtSeconds);
        derivativeFiltered += alpha * (dMeas - derivativeFiltered);
      } else {
        derivativeFiltered = dMeas;
      }

      pTerm = tunings.kp * errorMps;
      dTerm = -tunings.kd * derivativeFiltered;
      iTerm = integral;
      const bool baseEnabled = config.throttleBaseEnable && requestActiveNow;
      if (baseEnabled &&
          targetRampedMps > config.throttleBaseActivationMinMps) {
        const float baseAt0 =
            clampf(config.throttleBaseAtZeroMpsPercent, 0.0f, 100.0f);
        const float baseAtMax =
            clampf(config.throttleBaseAtMaxSpeedPercent, 0.0f, 100.0f);
        const float denom = (maxSpeed > 0.001f) ? maxSpeed : 0.001f;
        const float ratio = clampf(targetRampedMps / denom, 0.0f, 1.0f);
        throttleBasePercent = baseAt0 + (baseAtMax - baseAt0) * ratio;
        throttleBasePercent = clampf(throttleBasePercent, 0.0f, 100.0f);
        throttleBaseActive = true;
      } else {
        throttleBasePercent = 0.0f;
        throttleBaseActive = false;
      }

      float pidPreOutput = pTerm + iTerm + dTerm;
      float pidSatMin = kOutputMinPercent;
      float pidSatMax = kOutputMaxPercent;
      if (throttleBaseActive) {
        const float upMax =
            clampf(config.throttleBasePidDeltaUpMaxPercent, 0.0f, 100.0f);
        const float downMax =
            clampf(config.throttleBasePidDeltaDownMaxPercent, 0.0f, 100.0f);
        pidSatMax =
            clampf(fminf(upMax, 100.0f - throttleBasePercent), 0.0f, 100.0f);
        pidSatMin = -clampf(fminf(downMax, throttleBasePercent), 0.0f, 100.0f);
      }
      const bool saturatedHigh = pidPreOutput > pidSatMax;
      const bool saturatedLow = pidPreOutput < pidSatMin;
      const bool pushingFurtherIntoSaturation =
          (saturatedHigh && errorMps > 0.0f) ||
          (saturatedLow && errorMps < 0.0f);

      if (!(saturatedHigh || saturatedLow) || !pushingFurtherIntoSaturation) {
        integral += tunings.ki * errorMps * dtSeconds;
      } else {
        const float unwindGain =
            config.integratorUnwindGain * antiWindupUnwindScale;
        integral -= (unwindGain * integral * dtSeconds);
      }

      const float unclampedIntegral = integral;
      integral = clampf(integral, -config.integralLimit, config.integralLimit);
      if (fabsf(unclampedIntegral - integral) > 1e-6f) {
        integratorClamped = true;
      }
      if ((saturatedHigh || saturatedLow) && pushingFurtherIntoSaturation) {
        integratorClamped = true;
      }

      iTerm = integral;
      pidUnsatOutput = pTerm + iTerm + dTerm;
      pidSatOutput = clampf(pidUnsatOutput, pidSatMin, pidSatMax);
      throttleSaturated = fabsf(pidUnsatOutput - pidSatOutput) > 1e-4f;
      throttlePidDeltaPercent = pidSatOutput;
      throttleCmdPreSlewPercent =
          throttleBaseActive ? (throttleBasePercent + throttlePidDeltaPercent)
                             : pidSatOutput;
      throttleRawPercent = clampf(throttleCmdPreSlewPercent, kOutputMinPercent,
                                  kOutputMaxPercent);

      const bool canUseLaunchAssist =
          !throttleBaseActive && controlActive &&
          launchAssistRemainingSec > 0.0f &&
          measuredFilteredMps <= config.minThrottleAssistMaxSpeedMps &&
          errorMps > (config.deadbandMps + 0.05f) &&
          config.minThrottlePercent > 0.0f;
      if (canUseLaunchAssist) {
        const float minThrottle =
            clampf(config.minThrottlePercent, 0.0f, 100.0f);
        if (throttleRawPercent < minThrottle) {
          throttleRawPercent = minThrottle;
        }
        launchAssistActive = true;
        throttleCmdPreSlewPercent = throttleRawPercent;
      }
      if (requestActiveNow) {
        if (launchAssistRemainingSec > 0.0f) {
          launchAssistRemainingSec -= dtSeconds;
          if (launchAssistRemainingSec < 0.0f) {
            launchAssistRemainingSec = 0.0f;
          }
        }
        if (feedbackLaunchGraceRemainingSec > 0.0f) {
          feedbackLaunchGraceRemainingSec -= dtSeconds;
          if (feedbackLaunchGraceRemainingSec < 0.0f) {
            feedbackLaunchGraceRemainingSec = 0.0f;
          }
        }
      }
      if (stallAssistActive) {
        // Hall stale under an active forward request: apply one bounded
        // recovery pulse. The final slew still limits how quickly this reaches
        // the ESC.
        integral = 0.0f;
        pidPrevError = 0.0f;
        firstRun = true;
        pTerm = 0.0f;
        iTerm = 0.0f;
        dTerm = 0.0f;
        pidUnsatOutput = 0.0f;
        pidSatOutput = 0.0f;
        throttleBasePercent = 0.0f;
        throttlePidDeltaPercent = 0.0f;
        throttleBaseActive = false;
        throttleRawPercent =
            clampf(config.stallAssistThrottlePercent, 0.0f, 100.0f);
        throttleCmdPreSlewPercent = throttleRawPercent;
        throttleSaturated = false;
        integratorClamped = true;
        launchAssistActive = false;
      }
      if (feedbackGraceActive && !launchAssistActive && !stallAssistActive) {
        // Reuse existing launch fields for observability of startup grace.
        launchAssistActive = true;
      }

      pidPrevError = errorMps;
      firstRun = false;
    }

    // Aplicar slew de throttle tanto en NORMAL como en OVERSPEED.
    // En FAILSAFE se conserva corte inmediato.
    const float throttleUpStep = config.throttleSlewUpPctPerSec * dtSeconds;
    const float throttleDownStep = config.throttleSlewDownPctPerSec * dtSeconds;
    if (throttleRawPercent > throttleFilteredPercent) {
      const float delta = throttleRawPercent - throttleFilteredPercent;
      throttleFilteredPercent +=
          (delta < throttleUpStep) ? delta : throttleUpStep;
    } else if (throttleRawPercent < throttleFilteredPercent) {
      const float delta = throttleFilteredPercent - throttleRawPercent;
      throttleFilteredPercent -=
          (delta < throttleDownStep) ? delta : throttleDownStep;
    }
    throttleFilteredPercent =
        clampf(throttleFilteredPercent, kOutputMinPercent, kOutputMaxPercent);
    if (throttleFilteredPercent < 0.01f) {
      throttleFilteredPercent = 0.0f;
    }
    throttlePercent = throttleFilteredPercent;

    const float brakeSlewUpStep =
        config.overspeedBrakeSlewUpPctPerSec * dtSeconds;
    const float brakeSlewDownStep =
        config.overspeedBrakeSlewDownPctPerSec * dtSeconds;
    if (overspeedBrakeRawPercent > overspeedBrakeFilteredPercent) {
      const float delta =
          overspeedBrakeRawPercent - overspeedBrakeFilteredPercent;
      overspeedBrakeFilteredPercent +=
          (delta < brakeSlewUpStep) ? delta : brakeSlewUpStep;
    } else if (overspeedBrakeRawPercent < overspeedBrakeFilteredPercent) {
      const float delta =
          overspeedBrakeFilteredPercent - overspeedBrakeRawPercent;
      overspeedBrakeFilteredPercent -=
          (delta < brakeSlewDownStep) ? delta : brakeSlewDownStep;
    }
    overspeedBrakeFilteredPercent = clampf(overspeedBrakeFilteredPercent, 0.0f,
                                           config.overspeedBrakeMaxPercent);
    if (overspeedBrakeFilteredPercent < 0.01f) {
      overspeedBrakeFilteredPercent = 0.0f;
    }
    brakePercent = overspeedBrakeFilteredPercent;
    if (brakePercent > kBrakeThrottleInhibitThresholdPercent) {
      throttleRawPercent = 0.0f;
      throttleFilteredPercent = 0.0f;
      throttlePercent = 0.0f;
      throttleCmdPreSlewPercent = 0.0f;
    }
  }

  output.throttlePercent = throttlePercent;
  output.brakePercent = brakePercent;
  output.targetRampedMps = targetRampedMps;
  output.measuredRawMps = measuredRawMps;
  output.measuredFilteredMps = measuredFilteredMps;
  output.errorMps = errorMps;
  output.pTerm = pTerm;
  output.iTerm = iTerm;
  output.dTerm = dTerm;
  output.pidUnsatOutput = pidUnsatOutput;
  output.pidSatOutput = pidSatOutput;
  output.throttleBasePercent = throttleBasePercent;
  output.throttlePidDeltaPercent = throttlePidDeltaPercent;
  output.throttleCmdPreSlewPercent = throttleCmdPreSlewPercent;
  output.throttleBaseActive = throttleBaseActive;
  output.throttleCmdRawPercent = throttleRawPercent;
  output.throttleCmdFilteredPercent = throttleFilteredPercent;
  output.throttleSaturated = throttleSaturated;
  output.integratorClamped = integratorClamped;
  output.launchAssistActive = launchAssistActive;
  output.launchAssistRemainingMs = static_cast<uint16_t>(
      clampf(fmaxf(launchAssistRemainingSec, feedbackLaunchGraceRemainingSec) *
                 1000.0f,
             0.0f, 65535.0f));
  output.stallAssistActive = (mode == SpeedPidMode::kStallAssist);
  output.stallLockoutActive = (mode == SpeedPidMode::kStallLockout);
  output.stallAssistRemainingMs = static_cast<uint16_t>(
      clampf(stallAssistRemainingSec * 1000.0f, 0.0f, 65535.0f));
  output.overspeedErrorMps = overspeedErrorMps;
  output.overspeedBrakeRawPercent = overspeedBrakeRawPercent;
  output.overspeedBrakeFilteredPercent = overspeedBrakeFilteredPercent;
  output.overspeedHoldActive =
      (mode == SpeedPidMode::kOverspeed) && (overspeedHoldRemainingSec > 0.0f);
  output.overspeedHoldRemainingMs = static_cast<uint16_t>(
      clampf(overspeedHoldRemainingSec * 1000.0f, 0.0f, 65535.0f));
  output.feedbackOk = feedbackOk;
  output.failsafeActive =
      (mode == SpeedPidMode::kFailsafe || mode == SpeedPidMode::kStallLockout);
  output.overspeedActive = (mode == SpeedPidMode::kOverspeed);
  output.mode = mode;
  if (!state_.initialized || !state_.enabled) {
    return false;
  }
  state_.mode = mode;
  state_.feedbackOk = feedbackOk;
  state_.failsafeActive = output.failsafeActive;
  state_.overspeedActive = output.overspeedActive;
  state_.targetRawMps = targetRawMps;
  state_.targetRampedMps = targetRampedMps;
  state_.measuredMps = measuredRawMps;
  state_.measuredFilteredMps = measuredFilteredMps;
  state_.errorMps = errorMps;
  state_.pTerm = pTerm;
  state_.iTerm = iTerm;
  state_.dTerm = dTerm;
  state_.pidUnsatOutput = pidUnsatOutput;
  state_.pidSatOutput = pidSatOutput;
  state_.throttleBasePercent = throttleBasePercent;
  state_.throttlePidDeltaPercent = throttlePidDeltaPercent;
  state_.throttleCmdPreSlewPercent = throttleCmdPreSlewPercent;
  state_.throttleBaseActive = throttleBaseActive;
  state_.throttleCmdRawPercent = throttleRawPercent;
  state_.throttleCmdFilteredPercent = throttleFilteredPercent;
  state_.overspeedErrorMps = overspeedErrorMps;
  state_.throttleCmdPercent = throttlePercent;
  state_.brakeCmdPercent = brakePercent;
  state_.overspeedBrakeRawPercent = overspeedBrakeRawPercent;
  state_.overspeedBrakeFilteredPercent = overspeedBrakeFilteredPercent;
  state_.throttleSaturated = throttleSaturated;
  state_.integratorClamped = integratorClamped;
  state_.launchAssistActive = launchAssistActive;
  state_.stallAssistActive = output.stallAssistActive;
  state_.stallLockoutActive = output.stallLockoutActive;
  state_.controlActive = controlActive;
  state_.launchAssistRemainingSec = launchAssistRemainingSec;
  state_.feedbackLaunchGraceRemainingSec = feedbackLaunchGraceRemainingSec;
  state_.stallAssistRemainingSec = stallAssistRemainingSec;
  state_.overspeedHoldRemainingSec = overspeedHoldRemainingSec;
  state_.integralTerm = integral;
  state_.prevError = pidPrevError;
  state_.firstRun = firstRun;
  state_.prevMeasuredMpsForDerivative = measuredForDerivative;
  state_.derivativeFiltered = derivativeFiltered;
  state_.derivativePrimed = derivativePrimed;
  state_.measuredFilterPrimed = measuredFilterPrimed;
  return true;
}
} // namespace salus
