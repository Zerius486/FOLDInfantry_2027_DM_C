#include "alg_yaw_velocity.h"

#include <math.h>
#include <stddef.h>

static const float kYawPi = 3.14159265358979323846f;
static float Clamp(float x, float low, float high) {
  return fminf(fmaxf(x, low), high);
}
static float Approach(float from, float to, float step) {
  return from + Clamp(to - from, -step, step);
}
float YawWrapPi(float angle) {
  if (!isfinite(angle)) {
    return 0.0f;
  }
  return remainderf(angle, 2.0f * kYawPi);
}
float YawRescaledDeadband(float value, float deadband) {
  if (!isfinite(value) || !isfinite(deadband) || deadband < 0.0f ||
      deadband >= 1.0f) {
    return 0.0f;
  }
  float magnitude = Clamp(fabsf(value), 0.0f, 1.0f);
  return copysignf(fmaxf(0.0f, magnitude - deadband) / (1.0f - deadband), value);
}
void YawVelocityReset(YawVelocityState *state, float measured_angle) {
  if (state != NULL) {
    *state = (YawVelocityState){.target_angle = YawWrapPi(measured_angle)};
  }
}
float YawVelocityStep(YawVelocityState *s, const YawVelocityConfig *c,
                      float angle, float rate, float delta, float dt,
                      bool enabled) {
  if (s == NULL) {
    return 0.0f;
  }
  if (!enabled || c == NULL || !isfinite(angle) || !isfinite(rate) ||
      !isfinite(delta) || !isfinite(dt) || dt <= 0.0f ||
      !isfinite(c->max_dt) || dt > c->max_dt ||
      !isfinite(c->position_kp) || c->position_kp <= 0.0f ||
      !isfinite(c->max_world_rate) || c->max_world_rate <= 0.0f ||
      !isfinite(c->max_input_accel) || c->max_input_accel <= 0.0f ||
      !isfinite(c->max_output_accel) || c->max_output_accel <= 0.0f ||
      !isfinite(c->max_target_lead) || c->max_target_lead <= 0.0f ||
      c->max_target_lead >= kYawPi) {
    YawVelocityReset(s, angle);
    return 0.0f;
  }
  if (!s->active) {
    YawVelocityReset(s, angle);
    s->active = true;
    return 0.0f;
  }
  s->input_rate = Approach(s->input_rate,
      Clamp(rate, -c->max_world_rate, c->max_world_rate), c->max_input_accel * dt);
  s->target_angle = YawWrapPi(s->target_angle + s->input_rate * dt + delta);
  float error = YawWrapPi(s->target_angle - angle);
  // Only discard unreachable accumulated OPERATOR demand. A passive
  // disturbance must not redefine the heading to which we return.
  if (fabsf(rate) > 0.0f || fabsf(s->input_rate) > 0.0f || fabsf(delta) > 0.0f) {
    error = Clamp(error, -c->max_target_lead, c->max_target_lead);
    s->target_angle = YawWrapPi(angle + error);
  }
  s->error = error;
  float desired = Clamp(s->input_rate + c->position_kp * error,
                         -c->max_world_rate, c->max_world_rate);
  s->world_rate = Approach(s->world_rate, desired, c->max_output_accel * dt);
  return s->world_rate;
}
float YawJointVelocity(float previous, float world, float base, float direction,
                        float limit, float accel, float dt, bool enabled) {
  if (!enabled || !isfinite(previous) || !isfinite(world) || !isfinite(base) ||
      !isfinite(direction) || fabsf(direction) != 1.0f ||
      !isfinite(limit) || limit <= 0.0f || !isfinite(accel) || accel <= 0.0f ||
      !isfinite(dt) || dt <= 0.0f || dt > 0.02f) {
    return 0.0f;
  }
  float target = direction * Clamp(world - base, -limit, limit);
  return Clamp(Approach(previous, target, accel * dt), -limit, limit);
}
