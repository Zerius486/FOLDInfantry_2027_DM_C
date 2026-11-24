#ifndef APP_CHASSIS_LINK_H
#define APP_CHASSIS_LINK_H

#include <stdbool.h>
#include <stdint.h>

// 板间链路物理层选择：
//   1 = FDCAN3 经典 CAN（当前，8 字节/帧，100 Hz）
//   0 = 旧 UART7（保留回退；16/20 字节 + CRC16）
#ifndef BOARD_LINK_USE_CAN
#define BOARD_LINK_USE_CAN 1
#endif

// 指令归一化定标：vx/vy/wz 乘 10000 后放进 int16。
enum { kChassisLinkScale = 10000 };

#if BOARD_LINK_USE_CAN

// FDCAN3 只用于板间链路，不挂电机。11 位标准 ID。
enum {
  kChassisLinkCommandId = 0x100U,         // 云台板 -> 底盘板：vx/vy/wz
  kChassisLinkWheelFeedbackId = 0x110U,   // 底盘板 -> 云台板：四轮转速
  kChassisLinkStatusFeedbackId = 0x111U,  // 底盘板 -> 云台板：轮温/状态
};

enum {
  // 轮速用 ×100 而不是旧协议的 ×10000：int16 下 ×10000 只能到 ±3.27 rad/s，
  // M3508 正常转速会饱和。
  kChassisLinkWheelScale = 100,
  kChassisLinkOfflineTimeoutMs = 100U,
};

// 指令 flags：bit0 使能，bit1 小陀螺，bit2-3 保留，bit4-7 协议版本。
enum {
  kChassisLinkFlagEnable = 0x01U,
  kChassisLinkFlagAutoSpin = 0x02U,
  kChassisLinkFlagReservedMask = 0x0CU,
  kChassisLinkVersionShift = 4U,
  kChassisLinkVersion = 1U,
};

// 状态帧 error_code：bit0 指令超时。
enum {
  kChassisLinkErrorCommandTimeout = 0x01U,
};

#pragma pack(push, 1)

// 0x100：云台板 -> 底盘板，8 字节。
typedef struct {
  uint8_t seq;    // 帧序号，+1 回绕
  uint8_t flags;  // 见 kChassisLinkFlag*
  int16_t vx;     // 归一化 vx ×10000
  int16_t vy;     // 归一化 vy ×10000
  int16_t wz;     // 归一化 yaw rate ×10000
} ChassisCommandFrame;

// 0x110：底盘板 -> 云台板，8 字节。
typedef struct {
  int16_t wheel_omega[4];  // 四轮转速 ×100（rad/s）
} ChassisWheelFeedbackFrame;

// 0x111：底盘板 -> 云台板，8 字节。
typedef struct {
  uint8_t seq;
  uint8_t link_online;    // 1 = 底盘板认为指令链路在线
  uint8_t error_code;     // kChassisLinkError*
  uint8_t temperature[4]; // 四轮温度（℃）
  uint8_t version;        // kChassisLinkVersion
} ChassisStatusFeedbackFrame;

#pragma pack(pop)

// 帧长是协议的一部分，编译期卡死。
_Static_assert(sizeof(ChassisCommandFrame) == 8,
               "ChassisCommandFrame must be 8 bytes");
_Static_assert(sizeof(ChassisWheelFeedbackFrame) == 8,
               "ChassisWheelFeedbackFrame must be 8 bytes");
_Static_assert(sizeof(ChassisStatusFeedbackFrame) == 8,
               "ChassisStatusFeedbackFrame must be 8 bytes");

// 云台板发送的底盘指令（旧协议同名语义）。
typedef struct {
  float vx;
  float vy;
  float wz;
  bool enable;
  bool auto_spin;
  uint32_t last_rx_tick;
  uint32_t rx_frame_count;
  uint32_t rx_error_count;
  uint8_t last_seq;
} ChassisCommand;

// 底盘板接收/云台板接收的反馈状态。
typedef struct {
  float wheel_omega[4];
  uint8_t temperature[4];
  bool link_online;
  uint8_t error_code;
  uint32_t last_wheel_tick;
  uint32_t last_status_tick;
  uint32_t rx_frame_count;
  uint8_t last_seq;
} ChassisFeedback;

// 链路诊断计数；不参与控制。
typedef struct {
  uint32_t tx_command_count;
  uint32_t tx_feedback_frame_count;
  uint32_t rx_command_count;
  uint32_t rx_wheel_count;
  uint32_t rx_status_count;
  uint32_t rx_dlc_error;
  uint32_t rx_version_error;
  uint32_t rx_unknown_id;
  uint32_t rx_seq_gap;
  uint32_t rx_seq_duplicate;
  uint32_t timeout_count;
} ChassisLinkStats;

extern ChassisCommand g_chassis_command;
extern ChassisFeedback g_chassis_feedback;

// 初始化 FDCAN3 并启动链路接收。放在任务上下文（调度器启动后）调用。
void ChassisLinkInit(void);

// 云台板：发送 0x100 底盘指令，建议 100 Hz。
void ChassisLinkSendCommand(float vx, float vy, float wz, bool enable,
                            bool auto_spin);

// 底盘板：发送 0x110 + 0x111 反馈，建议 100 Hz。
void ChassisLinkSendFeedback(const float wheel_omega[4],
                             const uint8_t temperature[4], bool link_online,
                             uint8_t error_code);

// 超时/在线状态维护，建议 10 ms 调用。
void ChassisLinkUpdate(void);

bool ChassisLinkIsOnline(void);          // 底盘板：最近指令是否在线
bool ChassisLinkFeedbackIsOnline(void);  // 云台板：最近反馈是否在线
bool ChassisLinkGetCommand(ChassisCommand *out);
bool ChassisLinkGetFeedback(ChassisFeedback *out);
void ChassisLinkGetStats(ChassisLinkStats *out);

#else  // BOARD_LINK_USE_CAN == 0：旧 UART 回退

// 喵板 -> C 板底盘指令帧，定长 16 字节。
#pragma pack(push, 1)
typedef struct {
  uint8_t head[2];     // 'C','B'
  uint8_t seq;
  uint8_t flags;       // bit0 使能；bit1 小陀螺
  int16_t vx;
  int16_t vy;
  int16_t wz;
  int16_t reserved_0;
  int16_t reserved_1;
  uint16_t crc16;
} ChassisCommandFrame;

// C 板 -> 喵板反馈帧，定长 20 字节。
typedef struct {
  uint8_t head[2];        // 'C','F'
  uint8_t seq;
  uint8_t link_online;
  int16_t wheel_omega[4]; // 旧协议 ×10000
  uint8_t temperature[4];
  uint8_t error_code;
  uint8_t reserved;
  uint16_t crc16;
} ChassisFeedbackFrame;
#pragma pack(pop)

_Static_assert(sizeof(ChassisCommandFrame) == 16,
               "ChassisCommandFrame must be 16 bytes");
_Static_assert(sizeof(ChassisFeedbackFrame) == 20,
               "ChassisFeedbackFrame must be 20 bytes");

void ChassisLinkInit(void);
void ChassisLinkSendCommand(float vx, float vy, float wz, bool enable,
                            bool auto_spin);

#endif  // BOARD_LINK_USE_CAN

#endif  // APP_CHASSIS_LINK_H
