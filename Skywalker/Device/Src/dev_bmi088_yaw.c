#include "dev_bmi088_yaw.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

// Same numerical motion limits as the previous blocking startup check.
// Do not silently loosen these or discard spikes without measured evidence.
static const float kGyroRangeMax = 0.05f;
static const float kGyroMeanMax = 0.1f;
static const float kTwoPi = 6.28318530717958647692f;

static void ResetWindow(Bmi088YawObject *yaw) {
  yaw->samples = 0U;
  memset(yaw->mean, 0, sizeof(yaw->mean));
  memset(yaw->m2, 0, sizeof(yaw->m2));
}

static void ReportWindow(Bmi088YawObject *yaw, uint32_t now,
                          uint32_t reason, uint8_t axes) {
  // A read fault with no partial samples must not erase the last useful report.
  if (yaw->samples == 0U) return;
  Bmi088YawWindow report = {
      .samples = yaw->samples,
      .duration_ms = now - yaw->window_tick,
      .reject_reason = reason,
      .reject_axes = axes,
      .accepted = reason == 0U,
  };
  for (uint8_t i = 0; i < 3U; i++) {
    report.mean[i] = yaw->mean[i];
    report.range[i] = yaw->maximum[i] - yaw->minimum[i];
    report.stddev[i] = yaw->samples > 1U
        ? sqrtf(fmaxf(0.0f, yaw->m2[i] / (float)(yaw->samples - 1U))) : 0.0f;
  }
  yaw->last_window = report;
  if (reason != 0U) yaw->rejected_windows++;
}

static void LoseReadiness(Bmi088YawObject *yaw, uint32_t now,
                           Bmi088YawPhase phase, Bmi088Status status,
                           uint32_t reason) {
  ReportWindow(yaw, now, reason, 0U);
  ResetWindow(yaw);
  yaw->ready = false;
  yaw->rate = 0.0f;
  yaw->phase = phase;
  yaw->status = status;
  yaw->settle_tick = now;
}

void Bmi088YawInit(Bmi088YawObject *yaw, uint32_t now,
                   uint8_t axis, float sign) {
  if (yaw == NULL) return;
  *yaw = (Bmi088YawObject){
      .phase = kBmi088YawSettling,
      .status = kBmi088CalibrationPending,
      .last_tick = now,
      .settle_tick = now,
      .yaw_axis = axis,
      .yaw_sign = sign,
  };
}

void Bmi088YawUpdate(Bmi088YawObject *yaw, Bmi088Object *sensor, uint32_t now) {
  if (yaw == NULL) return;
  uint32_t elapsed = now - yaw->last_tick;
  if (elapsed == 0U) return; // never count the same tick as a new sample
  yaw->last_tick = now;

  Bmi088Status status = Bmi088Update(sensor);
  bool valid = status == kBmi088NoError && sensor != NULL && sensor->is_inited &&
      isfinite(sensor->gyro_sensitivity) && sensor->gyro_sensitivity > 0.0f &&
      isfinite(sensor->temperature) && yaw->yaw_axis < 3U &&
      isfinite(yaw->yaw_sign) && fabsf(yaw->yaw_sign) == 1.0f &&
      isfinite(yaw->angle);
  float raw[3] = {0};
  if (valid) {
    for (uint8_t i = 0; i < 3U; i++) {
      raw[i] = sensor->gyro_sensitivity * (float)sensor->raw.gyro[i];
      valid = valid && isfinite(raw[i]) && isfinite(sensor->corrected_gyro[i]);
    }
  }
  if (!valid) {
    yaw->read_errors++;
    // Do not leave a previously high heater duty latched on stale temperature.
    Bmi088HeaterPause(sensor);
    LoseReadiness(yaw, now, kBmi088YawReadFault,
        status == kBmi088NoError ? kBmi088NoSensor : status,
        kBmi088YawRejectRead);
    return;
  }
  if (sensor->is_heater_enabled) (void)Bmi088HeaterControl(sensor);

  if (elapsed > kBmi088YawMaxGapMs) {
    yaw->timing_errors++;
    LoseReadiness(yaw, now, kBmi088YawTimingFault,
                    kBmi088SampleTimingError, kBmi088YawRejectTiming);
    return;
  }
  if (yaw->ready) {
    yaw->rate = yaw->yaw_sign * sensor->corrected_gyro[yaw->yaw_axis];
    yaw->angle = remainderf(yaw->angle + yaw->rate * (float)elapsed * 0.001f, kTwoPi);
    yaw->phase = kBmi088YawReady;
    yaw->status = kBmi088NoError;
    return; // no online bias learning while motion control is active
  }
  yaw->rate = 0.0f;
  if ((uint32_t)(now - yaw->settle_tick) < kBmi088YawSettleMs) {
    yaw->phase = kBmi088YawSettling;
    yaw->status = kBmi088CalibrationPending;
    return;
  }
  yaw->phase = kBmi088YawCollecting;
  yaw->status = kBmi088CalibrationPending;
  if (yaw->samples == 0U) {
    yaw->window_tick = now;
    memcpy(yaw->minimum, raw, sizeof(raw));
    memcpy(yaw->maximum, raw, sizeof(raw));
  }
  yaw->samples++;
  for (uint8_t i = 0; i < 3U; i++) {
    float delta = raw[i] - yaw->mean[i];
    yaw->mean[i] += delta / (float)yaw->samples;
    yaw->m2[i] += delta * (raw[i] - yaw->mean[i]);
    yaw->minimum[i] = fminf(yaw->minimum[i], raw[i]);
    yaw->maximum[i] = fmaxf(yaw->maximum[i], raw[i]);
  }
  if (yaw->samples < kBmi088YawMinSamples ||
      (uint32_t)(now - yaw->window_tick) < kBmi088YawWindowMs) return;

  uint32_t reason = 0U;
  uint8_t axes = 0U;
  for (uint8_t i = 0; i < 3U; i++) {
    if (yaw->maximum[i] - yaw->minimum[i] > kGyroRangeMax) {
      reason |= kBmi088YawRejectRange;
      axes |= (uint8_t)(1U << i);
    }
    if (fabsf(yaw->mean[i]) > kGyroMeanMax) {
      reason |= kBmi088YawRejectMean;
      axes |= (uint8_t)(1U << i);
    }
  }
  ReportWindow(yaw, now, reason, axes);
  if (reason != 0U) {
    yaw->status = kBmi088CalibrateMotionError;
    ResetWindow(yaw); // a fresh window starts on the next tick, indefinitely
    return;
  }
  // Commit all three offsets only after the whole window passed. Preserve any
  // previous offset through failures. Newly corrected samples arrive next tick.
  Bmi088SetGyroOffset(sensor, yaw->mean);
  yaw->accepted_windows++;
  yaw->ready = true;
  yaw->rate = 0.0f;
  yaw->phase = kBmi088YawReady;
  yaw->status = kBmi088NoError;
  ResetWindow(yaw);
}
