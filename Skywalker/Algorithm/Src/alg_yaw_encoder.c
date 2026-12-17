#include "alg_yaw_encoder.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static const double kYawEncoderTwoPi = 6.283185307179586476925286766559;
static const float kYawEncoderRangeToleranceRad = 1e-3f;

static bool YawEncoderConfigIsValid(const YawEncoderConfig *config) {
  return config != NULL && isfinite(config->position_max) &&
         config->position_max > 0.0f && isfinite(config->zero_angle) &&
         isfinite(config->direction) && fabsf(config->direction) == 1.0f &&
         isfinite(config->reduction_ratio) && config->reduction_ratio > 0.0f;
}

void YawEncoderInit(YawEncoder *encoder, const YawEncoderConfig *config) {
  if (encoder == NULL) {
    return;
  }
  memset(encoder, 0, sizeof(*encoder));
  if (config != NULL) {
    encoder->config = *config;
  }
}

void YawEncoderReset(YawEncoder *encoder) {
  if (encoder == NULL) {
    return;
  }
  YawEncoderConfig saved_config = encoder->config;
  memset(encoder, 0, sizeof(*encoder));
  encoder->config = saved_config;
}

bool YawEncoderUpdate(YawEncoder *encoder, float raw_angle, uint8_t error_code,
                      uint32_t now_tick) {
  if (encoder == NULL || !YawEncoderConfigIsValid(&encoder->config)) {
    if (encoder != NULL) {
      encoder->valid = false;
      encoder->reject_count++;
    }
    return false;
  }

  // DM 正常反馈状态码为 0（失能）或 1（已使能），其余视为异常/故障帧，
  // 不更新 wraps 与 previous_raw，避免脏帧破坏多圈展开基准。
  if ((error_code != 0U && error_code != 1U) || !isfinite(raw_angle) ||
      fabsf(raw_angle) > encoder->config.position_max + kYawEncoderRangeToleranceRad) {
    encoder->valid = false;
    encoder->reject_count++;
    return false;
  }

  bool reset_unwrapping = !encoder->initialized;
  if (!reset_unwrapping && encoder->config.max_gap_ms > 0U &&
      (uint32_t)(now_tick - encoder->last_rx_tick) >
          encoder->config.max_gap_ms) {
    reset_unwrapping = true;
    encoder->gap_reset_count++;
  }

  if (reset_unwrapping) {
    encoder->wraps = 0;
    encoder->previous_raw = raw_angle;
    encoder->continuous_angle = (double)raw_angle;
    encoder->initialized = true;
  } else {
    double half_span = (double)encoder->config.position_max;
    double span = 2.0 * half_span;
    double delta = (double)raw_angle - (double)encoder->previous_raw;
    if (delta < -half_span) {
      encoder->wraps += 1;
    } else if (delta > half_span) {
      encoder->wraps -= 1;
    }
    encoder->previous_raw = raw_angle;
    encoder->continuous_angle =
        (double)raw_angle + (double)encoder->wraps * span;
  }

  double joint =
      (double)encoder->config.direction *
      (encoder->continuous_angle - (double)encoder->config.zero_angle) /
      (double)encoder->config.reduction_ratio;
  encoder->relative_angle = (float)remainder(joint, kYawEncoderTwoPi);
  encoder->last_rx_tick = now_tick;
  encoder->valid = isfinite(encoder->relative_angle);
  return encoder->valid;
}

bool YawEncoderIsFresh(const YawEncoder *encoder, uint32_t now_tick,
                       uint32_t timeout_ms) {
  if (encoder == NULL || !encoder->initialized || !encoder->valid) {
    return false;
  }
  return (uint32_t)(now_tick - encoder->last_rx_tick) <= timeout_ms;
}
