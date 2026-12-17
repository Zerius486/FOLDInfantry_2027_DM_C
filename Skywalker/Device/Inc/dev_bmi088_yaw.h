#ifndef DEV_BMI088_YAW_H
#define DEV_BMI088_YAW_H

#include "dev_bmi088.h"

// One call per task tick; calibration never delays, loops for samples, or
// reinitializes the sensor. Successful chip initialization is a prerequisite.
enum {
  kBmi088YawSettleMs = 200U,
  kBmi088YawWindowMs = 400U,
  kBmi088YawMinSamples = 200U,
  kBmi088YawMaxGapMs = 20U,
};

typedef enum {
  kBmi088YawSettling = 0,
  kBmi088YawCollecting,
  kBmi088YawReady,
  kBmi088YawReadFault,
  kBmi088YawTimingFault,
} Bmi088YawPhase;

typedef enum {
  kBmi088YawRejectNone = 0,
  kBmi088YawRejectRange = 1U << 0,
  kBmi088YawRejectMean = 1U << 1,
  kBmi088YawRejectRead = 1U << 2,
  kBmi088YawRejectTiming = 1U << 3,
} Bmi088YawReject;

typedef struct {
  uint32_t samples;
  uint32_t duration_ms;
  float mean[3];             // RAW sensor frame rad/s, not bias-corrected
  float range[3];
  float stddev[3];
  uint32_t reject_reason;    // bitmask, zero = accepted
  uint8_t reject_axes;       // bits 0..2
  bool accepted;
} Bmi088YawWindow;

typedef struct {
  Bmi088YawPhase phase;
  Bmi088Status status;
  bool ready;
  uint8_t yaw_axis;
  float yaw_sign;
  float angle;              // held across outages; missing motion is unknowable
  float rate;
  uint32_t last_tick;
  uint32_t settle_tick;
  uint32_t window_tick;
  uint32_t samples;
  float mean[3];
  float m2[3];
  float minimum[3];
  float maximum[3];
  Bmi088YawWindow last_window; // retained until another window is reported
  uint32_t accepted_windows;
  uint32_t rejected_windows;
  uint32_t read_errors;
  uint32_t timing_errors;
} Bmi088YawObject;

void Bmi088YawInit(Bmi088YawObject *yaw, uint32_t now,
                   uint8_t yaw_axis, float yaw_sign);
void Bmi088YawUpdate(Bmi088YawObject *yaw, Bmi088Object *sensor, uint32_t now);

#endif
