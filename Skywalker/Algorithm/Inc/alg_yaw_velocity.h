#ifndef ALG_YAW_VELOCITY_H
#define ALG_YAW_VELOCITY_H

#include <stdbool.h>

// Position outer loop for an actuator that ALREADY closes a velocity loop.
// All angles/rates use one right-handed, counter-clockwise-positive convention.
// Never subtract measured gimbal velocity again as an unfiltered unity-gain D term.
typedef struct {
  float position_kp;        // 1/s
  float max_world_rate;     // rad/s
  float max_input_accel;    // rad/s^2, operator command shaping
  float max_output_accel;   // rad/s^2, world velocity command shaping
  float max_target_lead;    // rad, bounds accumulated operator target while blocked
  float max_dt;            // s, a longer scheduling gap invalidates this step
} YawVelocityConfig;

typedef struct {
  float target_angle;
  float input_rate;
  float world_rate;
  float error;
  bool active;
} YawVelocityState;

float YawWrapPi(float angle);
float YawRescaledDeadband(float value, float deadband);
void YawVelocityReset(YawVelocityState *state, float measured_angle);
// Disabled, invalid feedback or invalid dt -> immediate zero and target follows
// measurement. The first valid step also captures measurement (no old target).
float YawVelocityStep(YawVelocityState *state, const YawVelocityConfig *config,
                      float measured_angle, float operator_rate,
                      float delta_angle, float dt, bool enabled);
// Convert WORLD velocity to JOINT velocity, then apply motor installation sign.
// Disabled/invalid -> immediate zero (not a ramped stop).
float YawJointVelocity(float previous_motor_rate, float world_rate,
                        float chassis_rate, float direction, float max_rate,
                        float max_accel, float dt, bool enabled);
#endif
