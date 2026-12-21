// Arithmetic extracted from ESP32_SALUS@037c1ed pid.cpp.
#include "salus_steering.hpp"
#include <math.h>
namespace salus {
constexpr float kFullRotationDegrees = 360.0f;
namespace {
float clampf(float v, float lo, float hi) {
  return v < lo ? lo : v > hi ? hi : v;
}
} // namespace
PidController::PidController()
    : kp_(0.0f), ki_(0.0f), kd_(0.0f), outMin_(-100.0f), outMax_(100.0f),
      integralTerm_(0.0f), integralMin_(-100.0f), integralMax_(100.0f),
      prevError_(0.0f), firstRun_(true), enabled_(true) {}

void PidController::setTunings(float kp, float ki, float kd) {
  kp_ = kp;
  ki_ = ki;
  kd_ = kd;
}

void PidController::setOutputLimits(float minOutput, float maxOutput) {
  if (minOutput > maxOutput) {
    const float tmp = minOutput;
    minOutput = maxOutput;
    maxOutput = tmp;
  }
  outMin_ = minOutput;
  outMax_ = maxOutput;
  integralTerm_ = clampf(integralTerm_, integralMin_, integralMax_);
}

void PidController::setIntegralLimits(float minIntegral, float maxIntegral) {
  if (minIntegral > maxIntegral) {
    const float tmp = minIntegral;
    minIntegral = maxIntegral;
    maxIntegral = tmp;
  }
  integralMin_ = minIntegral;
  integralMax_ = maxIntegral;
  integralTerm_ = clampf(integralTerm_, integralMin_, integralMax_);
}

void PidController::setEnabled(bool enabled) {
  enabled_ = enabled;
  if (!enabled_) {
    reset();
  }
}

bool PidController::enabled() const { return enabled_; }

void PidController::reset() {
  integralTerm_ = 0.0f;
  prevError_ = 0.0f;
  firstRun_ = true;
}

float PidController::update(float error, float dtSeconds) {
  if (!enabled_) {
    return 0.0f;
  }

  if (dtSeconds <= 0.0f) {
    dtSeconds = 1e-3f;
  }

  integralTerm_ += ki_ * error * dtSeconds;
  integralTerm_ = clampf(integralTerm_, integralMin_, integralMax_);

  float derivative = 0.0f;
  if (!firstRun_ && dtSeconds > 0.0f) {
    derivative = (error - prevError_) / dtSeconds;
  }

  float output = (kp_ * error) + integralTerm_ + (kd_ * derivative);
  output = clampf(output, outMin_, outMax_);

  prevError_ = error;
  firstRun_ = false;

  return output;
}

float normalizeAngleDegrees(float angle) {
  angle = fmodf(angle, kFullRotationDegrees);
  if (angle < 0.0f) {
    angle += kFullRotationDegrees;
  }
  return angle;
}

float wrapAngleDegrees(float angle) {
  angle = fmodf(angle, kFullRotationDegrees);
  if (angle > 180.0f) {
    angle -= kFullRotationDegrees;
  } else if (angle < -180.0f) {
    angle += kFullRotationDegrees;
  }
  return angle;
}

float computeAngleError(float setpointDeg, float measurementDeg) {
  const float normalizedSetpoint = normalizeAngleDegrees(setpointDeg);
  const float normalizedMeasurement = normalizeAngleDegrees(measurementDeg);
  return wrapAngleDegrees(normalizedSetpoint - normalizedMeasurement);
}

float mapRcValueToAngle(int rcValue, const SteeringCalibrationData &calibration,
                        float fallbackCenterDeg, float fallbackSpanDeg) {
  const float normalizedFallbackCenter =
      normalizeAngleDegrees(fallbackCenterDeg);
  float center = normalizedFallbackCenter;
  float leftLimit = normalizeAngleDegrees(fallbackCenterDeg - fallbackSpanDeg);
  float rightLimit = normalizeAngleDegrees(fallbackCenterDeg + fallbackSpanDeg);
  bool useCalibration = calibration.initialized;

  if (useCalibration) {
    center = normalizeAngleDegrees(calibration.adjustedCenterDeg);
    leftLimit = normalizeAngleDegrees(calibration.leftLimitDeg);
    rightLimit = normalizeAngleDegrees(calibration.rightLimitDeg);
  }

  float rcNorm = clampf(static_cast<float>(rcValue), -100.0f, 100.0f) / 100.0f;
  float leftSpan = useCalibration ? fabsf(wrapAngleDegrees(center - leftLimit))
                                  : fabsf(fallbackSpanDeg);
  float rightSpan = useCalibration
                        ? fabsf(wrapAngleDegrees(rightLimit - center))
                        : fabsf(fallbackSpanDeg);

  if (leftSpan < 0.001f) {
    leftSpan = fabsf(fallbackSpanDeg);
  }
  if (rightSpan < 0.001f) {
    rightSpan = fabsf(fallbackSpanDeg);
  }

  float target = center;
  if (rcNorm > 0.0f) {
    target = center + rightSpan * rcNorm;
  } else if (rcNorm < 0.0f) {
    target = center + leftSpan * rcNorm;
  }
  return normalizeAngleDegrees(target);
}

bool steeringCalibrationValid(const SteeringCalibrationData &c) {
  const float values[]{c.leftLimitDeg, c.rightLimitDeg, c.rawCenterDeg,
                       c.adjustedCenterDeg};
  if (!c.initialized)
    return false;
  for (float v : values)
    if (!isfinite(v) || v < 0 || v >= 360)
      return false;
  if (!isfinite(c.userOffsetDeg) || !isfinite(c.maxOffsetLeftDeg) ||
      !isfinite(c.maxOffsetRightDeg))
    return false;
  const float span = wrapAngleDegrees(c.rightLimitDeg - c.leftLimitDeg);
  if (!(span > .001f && span < 180 && c.userOffsetDeg >= -span / 2 &&
        c.userOffsetDeg <= span / 2))
    return false;
  return fabsf(
             computeAngleError(normalizeAngleDegrees(c.leftLimitDeg + span / 2),
                               c.rawCenterDeg)) < .001f &&
         fabsf(computeAngleError(
             normalizeAngleDegrees(c.rawCenterDeg + c.userOffsetDeg),
             c.adjustedCenterDeg)) < .001f &&
         fabsf(c.maxOffsetLeftDeg + span / 2) < .001f &&
         fabsf(c.maxOffsetRightDeg - span / 2) < .001f;
}
bool steeringCalibrationApply(SteeringCalibrationData &c, float left,
                              float right, float offset, uint64_t now) {
  if (!isfinite(left) || !isfinite(right) || !isfinite(offset))
    return false;
  SteeringCalibrationData next{};
  next.initialized = true;
  next.hasCalibration = true;
  next.leftLimitDeg = normalizeAngleDegrees(left);
  next.rightLimitDeg = normalizeAngleDegrees(right);
  const float half =
      wrapAngleDegrees(next.rightLimitDeg - next.leftLimitDeg) * .5f;
  next.rawCenterDeg = normalizeAngleDegrees(next.leftLimitDeg + half);
  next.maxOffsetLeftDeg = -half;
  next.maxOffsetRightDeg = half;
  next.userOffsetDeg = clampf(offset, -half, half);
  next.adjustedCenterDeg =
      normalizeAngleDegrees(next.rawCenterDeg + next.userOffsetDeg);
  next.lastCalibrationMs = static_cast<uint32_t>(now / 1000);
  if (!steeringCalibrationValid(next))
    return false;
  c = next;
  return true;
}
} // namespace salus
