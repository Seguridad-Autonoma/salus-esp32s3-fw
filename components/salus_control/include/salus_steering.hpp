#pragma once
#include <cstdint>
namespace salus {
struct SteeringCalibrationData {
  bool initialized = false;
  bool hasCalibration = false;
  float leftLimitDeg = 0.0f;
  float rightLimitDeg = 0.0f;
  float rawCenterDeg = 0.0f;
  float adjustedCenterDeg = 0.0f;
  float userOffsetDeg = 0.0f;
  float maxOffsetLeftDeg = -0.0f;
  float maxOffsetRightDeg = 0.0f;
  uint32_t lastCalibrationMs = 0;
};

class PidController {
public:
  PidController();

  void setTunings(float kp, float ki, float kd);
  void setOutputLimits(float minOutput, float maxOutput);
  void setIntegralLimits(float minIntegral, float maxIntegral);
  void setEnabled(bool enabled);
  bool enabled() const;
  void reset();

  float update(float error, float dtSeconds);

  float kp() const { return kp_; }
  float ki() const { return ki_; }
  float kd() const { return kd_; }
  float outputMin() const { return outMin_; }
  float outputMax() const { return outMax_; }

private:
  float kp_;
  float ki_;
  float kd_;
  float outMin_;
  float outMax_;
  float integralTerm_;
  float integralMin_;
  float integralMax_;
  float prevError_;
  bool firstRun_;
  bool enabled_;
};

float normalizeAngleDegrees(float angle);
float wrapAngleDegrees(float angle);
float computeAngleError(float setpointDeg, float measurementDeg);
float mapRcValueToAngle(int rcValue, const SteeringCalibrationData &calibration,
                        float fallbackCenterDeg, float fallbackSpanDeg);

bool steeringCalibrationValid(const SteeringCalibrationData &);
bool steeringCalibrationApply(SteeringCalibrationData &, float left,
                              float right, float offset, uint64_t now_us);
} // namespace salus
