#ifndef ALG_YAW_ENCODER_H
#define ALG_YAW_ENCODER_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
  float position_max;     // 协议位置半量程（rad），J4310 为 12.5
  float zero_angle;       // 云台前向与底盘前向对齐时的电机角（rad）
  float direction;        // +1 或 -1：将电机正方向映射到云台逆时针正相对角
  float reduction_ratio;  // 电机角 / 云台输出角（1:1 直驱为 1.0）
  uint32_t max_gap_ms;    // 超过该帧间隔则重置多圈计数（ms），0 表示不按间隔重置
} YawEncoderConfig;

typedef struct {
  YawEncoderConfig config;
  int32_t wraps;
  double continuous_angle;
  float previous_raw;
  float relative_angle;  // 云台相对底盘航向角（rad，[-pi, pi]，俯视逆时针为正）
  uint32_t last_rx_tick;
  uint32_t gap_reset_count;
  uint32_t reject_count;
  bool initialized;
  bool valid;
} YawEncoder;

void YawEncoderInit(YawEncoder *encoder, const YawEncoderConfig *config);
void YawEncoderReset(YawEncoder *encoder);
bool YawEncoderUpdate(YawEncoder *encoder, float raw_angle, uint8_t error_code,
                      uint32_t now_tick);
bool YawEncoderIsFresh(const YawEncoder *encoder, uint32_t now_tick,
                       uint32_t timeout_ms);

#endif  // ALG_YAW_ENCODER_H
