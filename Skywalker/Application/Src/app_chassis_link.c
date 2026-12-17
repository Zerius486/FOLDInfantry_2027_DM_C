#include "app_chassis_link.h"

#include <stddef.h>
#include <string.h>

#if BOARD_LINK_USE_CAN

#include "bsp_fdcan.h"
#include "cmsis_os2.h"
#include "fdcan.h"

// 板间链路（CAN v2）：
//   0x100 云台板 -> 底盘板：vx/vy/wz + 使能/小陀螺
//   0x110 底盘板 -> 云台板：四轮转速
//   0x111 底盘板 -> 云台板：轮温 + 链路状态
//
// 经典 CAN 8 字节/帧，FDCAN2（PB5 RX / PB6 TX）专用，不挂电机；yaw 电机
// 独占 FDCAN1。数据完整性由 CAN 控制器（CRC15 + ACK + 错误帧）保证；
// 应用层只做 DLC、ID、版本、seq、100 ms 超时。
//
// 不修改 BSP：继续使用 FdcanInit/FdcanTransmit。DLC 通过已存在的
// g_fdcan_object[index].rx_header 读取，不新增 BSP 接口。

// 板间链路总线。收发统一走这个宏，换总线只改这一处。
#define kChassisLinkFdcan (&hfdcan2)

enum {
  // seq 差值超过它视为旧帧/对端重启，直接丢弃，等下一帧。
  kChassisLinkSeqStaleThreshold = 127U,
};

typedef enum {
  kChassisLinkSeqAccept = 0,
  kChassisLinkSeqDuplicate,
  kChassisLinkSeqStale,
} ChassisLinkSeqResult;

static uint8_t g_chassis_link_seq;
static uint8_t g_chassis_link_feedback_seq;
static uint8_t g_chassis_link_yaw_seq;
static uint8_t g_chassis_link_yaw_feedback_seq;
static volatile bool g_chassis_link_initialized;
static volatile bool g_chassis_link_has_command;
static volatile bool g_chassis_link_has_feedback;
static volatile bool g_chassis_link_has_yaw_command;
static volatile bool g_chassis_link_has_yaw_feedback;
static volatile uint32_t g_chassis_link_last_command_tick;
static volatile uint32_t g_chassis_link_last_status_tick;
static volatile uint32_t g_chassis_link_last_yaw_command_tick;
static volatile uint32_t g_chassis_link_last_yaw_feedback_tick;
static volatile ChassisLinkStats g_chassis_link_stats;
static FdcanObject *g_chassis_link_fdcan_object;

ChassisCommand g_chassis_command;
ChassisFeedback g_chassis_feedback;
ChassisYawCommand g_chassis_yaw_command;
ChassisYawFeedback g_chassis_yaw_feedback;

static float ChassisLinkClampUnit(float value) {
  if (value != value) {
    return 0.0f;  // NaN
  }
  if (value > 1.0f) {
    return 1.0f;
  }
  if (value < -1.0f) {
    return -1.0f;
  }
  return value;
}

// yaw 物理量限幅：int16 / 1000 的最大值，NaN 归零。
static float ChassisLinkClampYaw(float value) {
  if (value != value) {
    return 0.0f;
  }
  if (value > 32.0f) {
    return 32.0f;
  }
  if (value < -32.0f) {
    return -32.0f;
  }
  return value;
}

static int16_t ChassisLinkFloatToInt16(float value, float scale) {
  float scaled = value * scale;
  if (scaled > 32767.0f) {
    scaled = 32767.0f;
  } else if (scaled < -32768.0f) {
    scaled = -32768.0f;
  }
  return (int16_t)scaled;
}

static void ChassisLinkPutInt16(uint8_t *data, int16_t value) {
  uint16_t raw = (uint16_t)value;
  data[0] = (uint8_t)(raw & 0xFFU);
  data[1] = (uint8_t)((raw >> 8) & 0xFFU);
}

static int16_t ChassisLinkGetInt16(const uint8_t *data) {
  return (int16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

static float ChassisLinkInt16ToUnit(int16_t value) {
  return ChassisLinkClampUnit((float)value / (float)kChassisLinkScale);
}

// 返回 ACCEPT 时，调用方更新 last_seq；DUPLICATE/STALE 都丢弃。
static ChassisLinkSeqResult ChassisLinkSeqCheck(uint8_t seq, uint8_t last_seq,
                                                bool has_last) {
  if (!has_last) {
    return kChassisLinkSeqAccept;
  }

  uint8_t delta = (uint8_t)(seq - last_seq);
  if (delta == 0U) {
    return kChassisLinkSeqDuplicate;
  }
  if (delta > (uint8_t)kChassisLinkSeqStaleThreshold) {
    return kChassisLinkSeqStale;
  }
  if (delta > 1U) {
    g_chassis_link_stats.rx_seq_gap += (uint32_t)(delta - 1U);
  }
  return kChassisLinkSeqAccept;
}

// 中断上下文。只做 DLC/ID/版本/seq 检查和状态更新，不做阻塞调用。
static void ChassisLinkRxCallback(uint32_t std_id, uint8_t *rx_buffer) {
  if (rx_buffer == NULL) {
    return;
  }

  FdcanObject *object = g_chassis_link_fdcan_object;
  if (object == NULL ||
      object->rx_header.DataLength != (uint32_t)FDCAN_DLC_BYTES_8) {
    g_chassis_link_stats.rx_dlc_error++;
    return;
  }

  uint8_t data[8];
  memcpy(data, rx_buffer, sizeof(data));
  uint32_t now = osKernelGetTickCount();

  switch (std_id) {
    case kChassisLinkCommandId: {
      uint8_t seq = data[0];
      uint8_t flags = data[1];
      uint8_t version =
          (uint8_t)((flags >> kChassisLinkVersionShift) & 0x0FU);
      bool field_relative = (flags & kChassisLinkFlagFieldRelative) != 0U;
      bool gimbal_relative = (flags & kChassisLinkFlagGimbalRelative) != 0U;

      if (version != (uint8_t)kChassisLinkVersion ||
          (flags & kChassisLinkFlagReservedMask) != 0U ||
          (field_relative && gimbal_relative)) {
        g_chassis_link_stats.rx_version_error++;
        g_chassis_command.rx_error_count++;
        return;
      }

      ChassisLinkSeqResult seq_result = ChassisLinkSeqCheck(
          seq, g_chassis_command.last_seq, ChassisLinkIsOnline());
      if (seq_result != kChassisLinkSeqAccept) {
        if (seq_result == kChassisLinkSeqDuplicate) {
          g_chassis_link_stats.rx_seq_duplicate++;
        } else {
          g_chassis_link_stats.rx_seq_gap++;
        }
        g_chassis_command.rx_error_count++;
        return;
      }

      g_chassis_command.vx = ChassisLinkInt16ToUnit(ChassisLinkGetInt16(&data[2]));
      g_chassis_command.vy = ChassisLinkInt16ToUnit(ChassisLinkGetInt16(&data[4]));
      g_chassis_command.wz = ChassisLinkInt16ToUnit(ChassisLinkGetInt16(&data[6]));
      g_chassis_command.enable = (flags & kChassisLinkFlagEnable) != 0U;
      g_chassis_command.auto_spin = (flags & kChassisLinkFlagAutoSpin) != 0U;
      g_chassis_command.field_relative = field_relative;
      g_chassis_command.gimbal_relative = gimbal_relative;
      g_chassis_command.last_seq = seq;
      g_chassis_command.last_rx_tick = now;
      g_chassis_command.rx_frame_count++;
      g_chassis_link_last_command_tick = now;
      g_chassis_link_has_command = true;
      g_chassis_link_stats.rx_command_count++;
      break;
    }

    case kChassisLinkYawCommandId: {
      uint8_t seq = data[0];
      uint8_t flags = data[1];
      uint8_t version =
          (uint8_t)((flags >> kChassisLinkVersionShift) & 0x0FU);

      if (version != (uint8_t)kChassisLinkVersion ||
          (flags & kChassisLinkYawCommandReservedMask) != 0U ||
          data[4] != 0U || data[5] != 0U || data[6] != 0U || data[7] != 0U) {
        g_chassis_link_stats.rx_version_error++;
        return;
      }

      ChassisLinkSeqResult seq_result = ChassisLinkSeqCheck(
          seq, g_chassis_yaw_command.last_seq, ChassisLinkIsYawOnline());
      if (seq_result != kChassisLinkSeqAccept) {
        if (seq_result == kChassisLinkSeqDuplicate) {
          g_chassis_link_stats.rx_seq_duplicate++;
        } else {
          g_chassis_link_stats.rx_seq_gap++;
        }
        return;
      }

      g_chassis_yaw_command.yaw_rate =
          (float)ChassisLinkGetInt16(&data[2]) / (float)kChassisLinkYawScale;
      g_chassis_yaw_command.last_seq = seq;
      g_chassis_yaw_command.last_rx_tick = now;
      g_chassis_yaw_command.rx_frame_count++;
      g_chassis_link_last_yaw_command_tick = now;
      g_chassis_link_has_yaw_command = true;
      g_chassis_link_stats.rx_yaw_command_count++;
      break;
    }

    case kChassisLinkWheelFeedbackId: {
      for (uint32_t i = 0U; i < 4U; i++) {
        g_chassis_feedback.wheel_omega[i] =
            (float)ChassisLinkGetInt16(&data[i * 2U]) /
            (float)kChassisLinkWheelScale;
      }
      g_chassis_feedback.last_wheel_tick = now;
      g_chassis_feedback.rx_frame_count++;
      g_chassis_link_stats.rx_wheel_count++;
      break;
    }

    case kChassisLinkStatusFeedbackId: {
      if (data[7] != (uint8_t)kChassisLinkVersion) {
        g_chassis_link_stats.rx_version_error++;
        return;
      }

      uint8_t seq = data[0];
      ChassisLinkSeqResult seq_result = ChassisLinkSeqCheck(
          seq, g_chassis_feedback.last_seq, ChassisLinkFeedbackIsOnline());
      if (seq_result != kChassisLinkSeqAccept) {
        if (seq_result == kChassisLinkSeqDuplicate) {
          g_chassis_link_stats.rx_seq_duplicate++;
        } else {
          g_chassis_link_stats.rx_seq_gap++;
        }
        return;
      }

      g_chassis_feedback.link_online = data[1] != 0U;
      g_chassis_feedback.error_code = data[2];
      memcpy(g_chassis_feedback.temperature, &data[3], 4U);
      g_chassis_feedback.last_seq = seq;
      g_chassis_feedback.last_status_tick = now;
      g_chassis_feedback.rx_frame_count++;
      g_chassis_link_last_status_tick = now;
      g_chassis_link_has_feedback = true;
      g_chassis_link_stats.rx_status_count++;
      break;
    }

    case kChassisLinkYawFeedbackId: {
      uint8_t seq = data[0];
      uint8_t flags = data[1];
      uint8_t version =
          (uint8_t)((flags >> kChassisLinkVersionShift) & 0x0FU);

      if (version != (uint8_t)kChassisLinkVersion ||
          (flags & kChassisLinkYawFeedbackReservedMask) != 0U) {
        g_chassis_link_stats.rx_version_error++;
        return;
      }

      ChassisLinkSeqResult seq_result = ChassisLinkSeqCheck(
          seq, g_chassis_yaw_feedback.last_seq, ChassisLinkYawFeedbackIsOnline());
      if (seq_result != kChassisLinkSeqAccept) {
        if (seq_result == kChassisLinkSeqDuplicate) {
          g_chassis_link_stats.rx_seq_duplicate++;
        } else {
          g_chassis_link_stats.rx_seq_gap++;
        }
        return;
      }

      g_chassis_yaw_feedback.angle =
          (float)ChassisLinkGetInt16(&data[3]) / (float)kChassisLinkYawScale;
      g_chassis_yaw_feedback.omega =
          (float)ChassisLinkGetInt16(&data[5]) / (float)kChassisLinkYawScale;
      g_chassis_yaw_feedback.error_code = data[2];
      g_chassis_yaw_feedback.temperature = data[7];
      g_chassis_yaw_feedback.command_online =
          (flags & kChassisLinkYawFeedbackCommandOnline) != 0U;
      g_chassis_yaw_feedback.motor_feedback_online =
          (flags & kChassisLinkYawFeedbackMotorOnline) != 0U;
      g_chassis_yaw_feedback.chassis_imu_ready =
          (flags & kChassisLinkYawFeedbackChassisImuReady) != 0U;
      g_chassis_yaw_feedback.fault_latched =
          (flags & kChassisLinkYawFeedbackFaultLatched) != 0U;
      g_chassis_yaw_feedback.last_seq = seq;
      g_chassis_yaw_feedback.last_rx_tick = now;
      g_chassis_yaw_feedback.rx_frame_count++;
      g_chassis_link_last_yaw_feedback_tick = now;
      g_chassis_link_has_yaw_feedback = true;
      g_chassis_link_stats.rx_yaw_feedback_count++;
      break;
    }

    default:
      g_chassis_link_stats.rx_unknown_id++;
      break;
  }
}

void ChassisLinkInit(void) {
  if (g_chassis_link_initialized) {
    return;
  }

  memset((void *)&g_chassis_command, 0, sizeof(g_chassis_command));
  memset((void *)&g_chassis_feedback, 0, sizeof(g_chassis_feedback));
  memset((void *)&g_chassis_yaw_command, 0, sizeof(g_chassis_yaw_command));
  memset((void *)&g_chassis_yaw_feedback, 0, sizeof(g_chassis_yaw_feedback));
  memset((void *)&g_chassis_link_stats, 0, sizeof(g_chassis_link_stats));
  g_chassis_link_seq = 0U;
  g_chassis_link_feedback_seq = 0U;
  g_chassis_link_yaw_seq = 0U;
  g_chassis_link_yaw_feedback_seq = 0U;
  g_chassis_link_has_command = false;
  g_chassis_link_has_feedback = false;
  g_chassis_link_has_yaw_command = false;
  g_chassis_link_has_yaw_feedback = false;
  g_chassis_link_last_command_tick = 0U;
  g_chassis_link_last_status_tick = 0U;
  g_chassis_link_last_yaw_command_tick = 0U;
  g_chassis_link_last_yaw_feedback_tick = 0U;

  // FdcanIndex() 把 &hfdcan2 映射到 1；先指向它，避免初始化瞬间收到帧时
  // 回调看到 NULL。FdcanInit 之后再用句柄核对一次。
  g_chassis_link_fdcan_object = &g_fdcan_object[1];
  FdcanInit(kChassisLinkFdcan, ChassisLinkRxCallback);
  for (uint32_t i = 0U; i < (uint32_t)kFdcanNbr; i++) {
    if (g_fdcan_object[i].hfdcan == kChassisLinkFdcan) {
      g_chassis_link_fdcan_object = &g_fdcan_object[i];
      break;
    }
  }

  g_chassis_link_initialized = true;
}

void ChassisLinkSendCommand(float vx, float vy, float wz, bool enable,
                            bool auto_spin, bool field_relative,
                            bool gimbal_relative) {
  if (!g_chassis_link_initialized) {
    return;
  }

  if (gimbal_relative) {
    field_relative = false;
  }

  uint8_t data[8];
  data[0] = g_chassis_link_seq++;
  data[1] = (uint8_t)((enable ? kChassisLinkFlagEnable : 0U) |
                      (auto_spin ? kChassisLinkFlagAutoSpin : 0U) |
                      (field_relative ? kChassisLinkFlagFieldRelative : 0U) |
                      (gimbal_relative ? kChassisLinkFlagGimbalRelative : 0U) |
                      ((uint8_t)kChassisLinkVersion << kChassisLinkVersionShift));

  ChassisLinkPutInt16(
      &data[2],
      ChassisLinkFloatToInt16(ChassisLinkClampUnit(vx), (float)kChassisLinkScale));
  ChassisLinkPutInt16(
      &data[4],
      ChassisLinkFloatToInt16(ChassisLinkClampUnit(vy), (float)kChassisLinkScale));
  ChassisLinkPutInt16(
      &data[6],
      ChassisLinkFloatToInt16(ChassisLinkClampUnit(wz), (float)kChassisLinkScale));

  FdcanTransmit(kChassisLinkFdcan, data, (uint32_t)sizeof(data),
                (uint32_t)kChassisLinkCommandId);
  g_chassis_link_stats.tx_command_count++;
}

void ChassisLinkSendFeedback(const float wheel_omega[4],
                             const uint8_t temperature[4], bool link_online,
                             uint8_t error_code) {
  if (!g_chassis_link_initialized || wheel_omega == NULL ||
      temperature == NULL) {
    return;
  }

  uint8_t wheel[8];
  for (uint32_t i = 0U; i < 4U; i++) {
    ChassisLinkPutInt16(&wheel[i * 2U],
                        ChassisLinkFloatToInt16(wheel_omega[i],
                                                (float)kChassisLinkWheelScale));
  }
  FdcanTransmit(kChassisLinkFdcan, wheel, (uint32_t)sizeof(wheel),
                (uint32_t)kChassisLinkWheelFeedbackId);

  uint8_t status[8];
  status[0] = g_chassis_link_feedback_seq++;
  status[1] = link_online ? 1U : 0U;
  status[2] = error_code;
  memcpy(&status[3], temperature, 4U);
  status[7] = (uint8_t)kChassisLinkVersion;
  FdcanTransmit(kChassisLinkFdcan, status, (uint32_t)sizeof(status),
                (uint32_t)kChassisLinkStatusFeedbackId);

  g_chassis_link_stats.tx_feedback_frame_count += 2U;
}

void ChassisLinkSendYawCommand(float yaw_rate) {
  if (!g_chassis_link_initialized) {
    return;
  }

  uint8_t data[8] = {0};
  data[0] = g_chassis_link_yaw_seq++;
  data[1] = (uint8_t)((uint8_t)kChassisLinkVersion << kChassisLinkVersionShift);
  ChassisLinkPutInt16(
      &data[2],
      ChassisLinkFloatToInt16(ChassisLinkClampYaw(yaw_rate),
                              (float)kChassisLinkYawScale));

  FdcanTransmit(kChassisLinkFdcan, data, (uint32_t)sizeof(data),
                (uint32_t)kChassisLinkYawCommandId);
  g_chassis_link_stats.tx_yaw_command_count++;
}

void ChassisLinkSendYawFeedback(const ChassisYawFeedback *feedback,
                                bool command_online) {
  if (!g_chassis_link_initialized || feedback == NULL) {
    return;
  }

  uint8_t data[8] = {0};
  data[0] = g_chassis_link_yaw_feedback_seq++;
  data[1] = (uint8_t)((command_online ? kChassisLinkYawFeedbackCommandOnline : 0U) |
                      (feedback->motor_feedback_online
                           ? kChassisLinkYawFeedbackMotorOnline
                           : 0U) |
                      (feedback->chassis_imu_ready
                           ? kChassisLinkYawFeedbackChassisImuReady
                           : 0U) |
                      (feedback->fault_latched ? kChassisLinkYawFeedbackFaultLatched : 0U) |
                      ((uint8_t)kChassisLinkVersion << kChassisLinkVersionShift));
  data[2] = feedback->error_code;
  ChassisLinkPutInt16(
      &data[3],
      ChassisLinkFloatToInt16(ChassisLinkClampYaw(feedback->angle),
                              (float)kChassisLinkYawScale));
  ChassisLinkPutInt16(
      &data[5],
      ChassisLinkFloatToInt16(ChassisLinkClampYaw(feedback->omega),
                              (float)kChassisLinkYawScale));
  data[7] = feedback->temperature;

  FdcanTransmit(kChassisLinkFdcan, data, (uint32_t)sizeof(data),
                (uint32_t)kChassisLinkYawFeedbackId);
  g_chassis_link_stats.tx_yaw_feedback_count++;
}

void ChassisLinkUpdate(void) {
  uint32_t now = osKernelGetTickCount();
  uint32_t primask = __get_PRIMASK();
  __disable_irq();

  if (g_chassis_link_has_command &&
      (uint32_t)(now - g_chassis_link_last_command_tick) >
          (uint32_t)kChassisLinkOfflineTimeoutMs) {
    g_chassis_command.vx = 0.0f;
    g_chassis_command.vy = 0.0f;
    g_chassis_command.wz = 0.0f;
    g_chassis_command.enable = false;
    g_chassis_command.auto_spin = false;
    g_chassis_command.field_relative = false;
    g_chassis_command.gimbal_relative = false;
    g_chassis_link_has_command = false;
    g_chassis_link_stats.timeout_count++;
  }

  if (g_chassis_link_has_yaw_command &&
      (uint32_t)(now - g_chassis_link_last_yaw_command_tick) >
          (uint32_t)kChassisLinkOfflineTimeoutMs) {
    g_chassis_yaw_command.yaw_rate = 0.0f;
    g_chassis_link_has_yaw_command = false;
    g_chassis_link_stats.yaw_timeout_count++;
  }

  if (g_chassis_link_has_feedback &&
      (uint32_t)(now - g_chassis_link_last_status_tick) >
          (uint32_t)kChassisLinkOfflineTimeoutMs) {
    g_chassis_feedback.link_online = false;
  }

  if (primask == 0U) {
    __enable_irq();
  }
}

bool ChassisLinkIsOnline(void) {
  if (!g_chassis_link_has_command) {
    return false;
  }
  return (uint32_t)(osKernelGetTickCount() - g_chassis_link_last_command_tick) <=
         (uint32_t)kChassisLinkOfflineTimeoutMs;
}

bool ChassisLinkIsYawOnline(void) {
  if (!g_chassis_link_has_yaw_command) {
    return false;
  }
  return (uint32_t)(osKernelGetTickCount() -
                    g_chassis_link_last_yaw_command_tick) <=
         (uint32_t)kChassisLinkOfflineTimeoutMs;
}

bool ChassisLinkFeedbackIsOnline(void) {
  if (!g_chassis_link_has_feedback) {
    return false;
  }
  return (uint32_t)(osKernelGetTickCount() - g_chassis_link_last_status_tick) <=
         (uint32_t)kChassisLinkOfflineTimeoutMs;
}

bool ChassisLinkYawFeedbackIsOnline(void) {
  if (!g_chassis_link_has_yaw_feedback) {
    return false;
  }
  return (uint32_t)(osKernelGetTickCount() -
                    g_chassis_link_last_yaw_feedback_tick) <=
         (uint32_t)kChassisLinkOfflineTimeoutMs;
}

bool ChassisLinkGetCommand(ChassisCommand *out) {
  if (out == NULL) {
    return false;
  }
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  *out = g_chassis_command;
  bool online = ChassisLinkIsOnline();
  if (primask == 0U) {
    __enable_irq();
  }
  return online;
}

bool ChassisLinkGetFeedback(ChassisFeedback *out) {
  if (out == NULL) {
    return false;
  }
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  *out = g_chassis_feedback;
  bool online = ChassisLinkFeedbackIsOnline();
  if (primask == 0U) {
    __enable_irq();
  }
  return online;
}

bool ChassisLinkGetYawCommand(ChassisYawCommand *out) {
  if (out == NULL) {
    return false;
  }
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  *out = g_chassis_yaw_command;
  bool online = ChassisLinkIsYawOnline();  // 不让新中断把旧快照判成在线
  if (primask == 0U) {
    __enable_irq();
  }
  return online;
}

bool ChassisLinkGetYawFeedback(ChassisYawFeedback *out) {
  if (out == NULL) {
    return false;
  }
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  *out = g_chassis_yaw_feedback;
  bool online = ChassisLinkYawFeedbackIsOnline();
  if (primask == 0U) {
    __enable_irq();
  }
  return online;
}

void ChassisLinkGetStats(ChassisLinkStats *out) {
  if (out == NULL) {
    return;
  }
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  *out = g_chassis_link_stats;
  if (primask == 0U) {
    __enable_irq();
  }
}

#else  // BOARD_LINK_USE_CAN == 0：旧 UART7 回退

#include "alg_crc.h"
#include "bsp_uart.h"
#include "usart.h"  // huart7

enum {
  kCommandHead0 = 'C',
  kCommandHead1 = 'B',
  kFlagEnable = 0x01U,
  kFlagAutoSpin = 0x02U,
};

static uint8_t g_chassis_link_seq;
static volatile bool g_chassis_link_initialized;

// UART7 接收回调（中断上下文）。底盘纯发送场景可留空。
static void ChassisLinkRxCallback(uint8_t *rx_buffer, uint16_t rx_length) {
  (void)rx_buffer;
  (void)rx_length;
}

void ChassisLinkInit(void) {
  if (g_chassis_link_initialized) {
    return;
  }
  g_chassis_link_initialized = true;
  UartInit(&huart7, ChassisLinkRxCallback);
}

void ChassisLinkSendCommand(float vx, float vy, float wz, bool enable,
                            bool auto_spin, bool field_relative,
                            bool gimbal_relative) {
  ChassisCommandFrame frame;
  (void)field_relative;
  (void)gimbal_relative;
  memset(&frame, 0, sizeof(frame));
  frame.head[0] = kCommandHead0;
  frame.head[1] = kCommandHead1;
  frame.seq = g_chassis_link_seq++;
  frame.flags = 0U;
  if (enable) {
    frame.flags |= kFlagEnable;
  }
  if (auto_spin) {
    frame.flags |= kFlagAutoSpin;
  }

  float cvx = vx < -1.0f ? -1.0f : (vx > 1.0f ? 1.0f : vx);
  float cvy = vy < -1.0f ? -1.0f : (vy > 1.0f ? 1.0f : vy);
  float cwz = wz < -1.0f ? -1.0f : (wz > 1.0f ? 1.0f : wz);
  frame.vx = (int16_t)(cvx * (float)kChassisLinkScale);
  frame.vy = (int16_t)(cvy * (float)kChassisLinkScale);
  frame.wz = (int16_t)(cwz * (float)kChassisLinkScale);

  frame.crc16 = GetCrc16((uint8_t *)&frame,
                         (uint16_t)(sizeof(frame) - sizeof(uint16_t)));
  UartTransmit(&huart7, (uint8_t *)&frame, (uint16_t)sizeof(frame));
}

#endif  // BOARD_LINK_USE_CAN
