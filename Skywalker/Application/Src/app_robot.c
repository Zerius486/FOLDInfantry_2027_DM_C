/**
 * @file app_robot.c
 * @brief 底盘板（FOLDInfantry_2027_DM_C，STM32H723 喵板）业务实现
 * @attention
 * 本工程是双板方案里的**底盘板**：
 *   - 云台板（FOLDInfantry_2027_DM_G）解析 DT7，把归一化的 vx/vy/wz、
 *     使能位和小陀螺位打成 0x100，经 FDCAN2 发给本板；
 *   - 本板跑完整底盘算法，回传 0x110（四轮转速）和 0x111（轮温/链路状态）。
 *
 * 总线分工（与 docs/chassis_link_protocol.md、任务要求一致）：
 *   FDCAN1 —— 达妙 YAW DM4310（DM-J4310-2EC）：实读 CAN ID 3 / 主机 ID 0x13，
 *             速度模式，发送 ID = 0x200 + 3 = 0x203；
 *   FDCAN2 —— 板间链路，由 app_chassis_link.c 独占，本文件不碰；
 *   FDCAN3 —— 4×M3508：反馈 0x201–0x204，控制 0x200（ID1–4 对应 slot0–3）。
 *
 * 任务分工：
 *   Manager（10 ms）—— ChassisLinkUpdate() + ChassisLinkSendFeedback()
 *                      + ChassisLinkSendYawFeedback()：超时清零、0x110/0x111 和
 *                      0x112 yaw 遥测（含底盘 IMU 就绪位）；
 *   Chassis（2 ms） —— ChassisLinkGetCommand()/ChassisLinkGetYawCommand()：
 *                      0x100 离线或未使能时四轮安全停车；0x101 离线/未使能时
 *                      yaw 目标置 0。正常时：轮速解算 -> 斜坡/停车清积分 ->
 *                      速度环 -> 0x200，yaw 角速度直写 DM4310 速度模式。
 *
 * 底盘板 BMI088（SPI2）提供车体航向和角速度，加热走 TIM3_CH4。
 * 0x100 v2 显式携带平移坐标系；0x101 v2 携带世界系云台角速度，
 * 本板减去本地车体角速度后按电机安装方向下发。运行时不从轮速推断静止学零偏。
 *
 * 帧格式、ID、定标、超时全部在 app_chassis_link.c/h 内实现，本文件不重复实现。
 */

#include "app_task.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "app_chassis_link.h"
#include "alg_yaw_encoder.h"
#include "alg_yaw_velocity.h"
#include "bsp_fdcan.h"
#include "cmsis_os2.h"
#include "dev_bmi088.h"
#include "dev_dji_motor.h"
#include "dev_dm_motor.h"
#include "fdcan.h"
#include "spi.h"
#include "tim.h"

// ============================================================================
// 任务周期、CAN 映射与达妙使能维护参数
// ============================================================================
enum {
  // Manager 10 ms：板间链路 100 Hz 反馈（0x110 + 0x111）。
  kChassisManagerPeriodMs = 10,
  // Chassis 2 ms：四轮速度环；PidConfig.sampling_time 必须与此一致。
  kChassisControlPeriodMs = 2,

  kChassisMotorCount = 4,
  kChassisCanDataLength = 8,

  // FDCAN3：M3508 反馈 0x201–0x204，控制帧 0x200（ID1–4 占 slot0–3）。
  kChassisWheelFeedbackIdBase = 0x201U,
  kChassisWheelCommandId = 0x200U,

  // FDCAN1：达妙 yaw。2026-11-26 实读：CAN ID = 3，Master ID = 0x13
  // （反馈帧 CAN ID 0x13、D[0]=0xD3 → 电机 ID 3）。控制 ID = 0x200 + 3 = 0x203。
  kChassisYawMotorId = 0x03U,
  kChassisYawMasterId = 0x13U,

  // 驱动上电独立使能；运动许可只控制速度，不阻止发送使能帧。
  kChassisDmEnableRetryPeriodMs = 100,
  kChassisDmFeedbackTimeoutMs = 100,
};

// 归一化指令 [-1,1] 的量程换算。与云台板发送端约定一致。
static const float kChassisMaxVxMps = 5.0f;
static const float kChassisMaxVyMps = 5.0f;
static const float kChassisMaxOmegaRadps = 10.0f;
// 小陀螺偏置由底盘板叠加（0x100 的 wz 不含该偏置）。
static const float kChassisAutoSpinOmegaRadps = 4.0f;
// 0x101 v3 carries joint velocity; retain the existing physical limits.
static const float kChassisYawMaxRadps = 5.0f;
static const float kChassisYawMaxAccelRadps2 = 40.0f;

// yaw 电机方向：实车确认 +1 rad/s 指令的转向；反了就改成 -1.0f。
static const float kChassisYawDirectionSign = -1.0f;

// 大 Yaw 编码器（DM4310 ±12.5 rad 多圈展开）：用于云台系 -> 底盘系平移变换。
// zero_angle 为云台前向与底盘前向对齐时的电机角（rad）；direction 将电机角正向
// 映射到俯视逆时针正的云台相对底盘航向；1:1 直驱对应 reduction_ratio = 1.0。
static const float kChassisYawEncoderZeroAngleRad = 0.0f;
static const float kChassisYawEncoderDirectionSign = -1.0f;
static const float kChassisYawEncoderReductionRatio = 1.0f;
enum { kChassisYawEncoderMaxGapMs = 300U };

// 临时：首次把达妙控制模式写成速度模式(3)并存储。确认成功后改回 0，
// 避免每次上电都写一次电机 flash（耐久约 1 万次）。
enum { kChassisYawSetVelocityMode = 0 };

// 正交轮（X 型）底盘几何，沿用原车参数。
static const float kChassisRadiusM = 0.15f;
static const float kChassisWheelRadiusM = 0.01f;

// 未接裁判系统时把电流指令折半，保证台架/无功率限制时的安全裕量。
static const float kChassisNoRefereeCurrentScale = 0.5f;

// BMI088：板载 IMU 用于车体航向（场坐标 -> 车体系）。
// 陀螺 Z 轴与符号沿用原车标定；改安装方向时只需要动这两个量。
enum { kChassisImuGyroZAxis = 2 };
static const float kChassisImuYawRateSign = 1.0f;
static const float kChassisImuHeaterTargetTemperatureC = 40.0f;

// 轮速给定斜坡（rad/s²），避免松杆/换向时给定阶跃让轮子冲过零点。
static const float kChassisWheelRampRadps2 = 600.0f;
// 停车收尾：目标轮速 ≈0 且实测已进窄带时清速度环积分，防止残余积分回弹。
static const float kChassisStopTargetRadps = 1.0f;
static const float kChassisStopOmegaBandRadps = 10.0f;

// BMI088 恒温 PID，沿用原车参数；采样周期与 Chassis 任务一致。
static PidConfig g_chassis_imu_heater_pid = {
    .kp = 0.20f,
    .ki = 0.03f,
    .kd = 0.0f,
    .sampling_time = (float)kChassisControlPeriodMs * 0.001f,
    .is_antiwindup_enabled = true,
    .output_max = 1.0f,
    .integral_max = 10.0f,
};

// ============================================================================
// 底盘应用状态
// ============================================================================
typedef struct {
  DjiMotor wheel[kChassisMotorCount];
  DmMotor yaw;
  YawEncoder yaw_encoder;
  volatile uint32_t yaw_last_rx_tick; // written by FDCAN1 ISR
  volatile bool yaw_fault_latched;     // driver fault requires inspection/restart
  uint32_t yaw_reenable_tick;     // 最近一次补发使能的时刻

  // BMI088：车体航向 + 控制周期（轮速斜坡与陀螺积分共用）。
  Bmi088Status imu_status;
  bool imu_ready;
  float yaw_angle;   // 航向（rad，连续，已 wrap 到 ±π）
  float yaw_rate;    // 航向角速度（rad/s）
  float control_dt;  // 实测控制周期（s）
  uint32_t imu_last_tick;
} ChassisApp;

static ChassisApp g_chassis_app;

// ============================================================================
// 小工具
// ============================================================================
static float ChassisClamp(float value, float min, float max) {
  if (value > max) {
    return max;
  }
  if (value < min) {
    return min;
  }
  return value;
}

// 轮温反馈是 uint8；NaN/负温按 0，超量程按 255。
static uint8_t ChassisTemperatureToU8(float temperature) {
  if (!(temperature > 0.0f)) {
    return 0U;
  }
  if (temperature > 255.0f) {
    return 255U;
  }
  return (uint8_t)temperature;
}

// 0x200：ID1–4 依次放在 4 个 slot，每路 int16 大端（DJI 协议）。
static void ChassisPackWheelCurrents(uint8_t tx_data[kChassisCanDataLength]) {
  memset(tx_data, 0, kChassisCanDataLength);
  for (uint8_t i = 0U; i < (uint8_t)kChassisMotorCount; i++) {
    int16_t units = DjiMotorCurrentAmperesToUnits(
        kDjiMotorM3508, g_chassis_app.wheel[i].state.given_current);
    tx_data[i * 2U] = (uint8_t)((uint16_t)units >> 8);
    tx_data[i * 2U + 1U] = (uint8_t)((uint16_t)units & 0xFFU);
  }
}

// ============================================================================
// CAN 接收回调（中断上下文，不做阻塞调用）
// ============================================================================
// FDCAN3：0x201–0x204 -> M3508 反馈。
static void ChassisWheelRxCallback(uint32_t std_id, uint8_t *rx_buffer) {
  if (rx_buffer == NULL) {
    return;
  }
  if (std_id >= (uint32_t)kChassisWheelFeedbackIdBase &&
      std_id < (uint32_t)kChassisWheelFeedbackIdBase +
                   (uint32_t)kChassisMotorCount) {
    DjiMotorUpdate(&g_chassis_app.wheel[std_id - kChassisWheelFeedbackIdBase],
                   rx_buffer);
  }
}

// FDCAN1：达妙 yaw 反馈帧 = 主机 ID 0x13（同时接受 CAN ID 3，便于台架回环）。
static void ChassisYawRxCallback(uint32_t std_id, uint8_t *rx_buffer) {
  if (rx_buffer == NULL ||
      g_fdcan_object[0].rx_header.DataLength != FDCAN_DLC_BYTES_8 ||
      (rx_buffer[0] & 0x0FU) != (uint8_t)kChassisYawMotorId) {
    return;
  }
  if (std_id == g_chassis_app.yaw.state.master_id ||
      std_id == g_chassis_app.yaw.state.id) {
    uint32_t now = osKernelGetTickCount();
    DmMotorUpdate(&g_chassis_app.yaw, rx_buffer);
    if (g_chassis_app.yaw.state.error_code >= 8U) {
      g_chassis_app.yaw_fault_latched = true;
    }
    (void)YawEncoderUpdate(&g_chassis_app.yaw_encoder,
                           g_chassis_app.yaw.state.angle,
                           g_chassis_app.yaw.state.error_code, now);
    g_chassis_app.yaw_last_rx_tick = now;
  }
}

// ============================================================================
// 初始化
// ============================================================================
static void ChassisInitMotors(void) {
  // M3508 速度环：2026-10-31 老 C 板四台逐台自动整定（车轮离地、8A 激励、
  // 80rad/s 上限、SIFt-RLS、response_time=0.1 → 带宽 40rad/s），结果取平均：
  //   0x201 kp=0.07635 ki=1.697   0x202 kp=0.07733 ki=1.593
  //   0x203 kp=0.07344 ki=1.510   0x204 kp=0.07334 ki=1.470
  //   平均 kp=0.07511 ki=1.5676（四台散差 5% 以内，共用一套增益）
  // kd 不用：速度反馈有量化/噪声。
  // integral_max 故意不取 output_max/ki(=9.34)，而是 2.5516：
  //   ki*integral_max = 4.0A（PID 输出侧），经 0.5 电流系数后最多贡献 2A，
  //   足够压过实测 0.5~1A 静摩擦，又不会在停车时用残余积分把轮子推过零点。
  //   这也是 ChassisClearIntegralAtStop() 配套的整定值。
  static PidConfig m3508_speed_pid = {
      .kp = 0.0751132f,
      .ki = 1.56763f,
      .kd = 0.0f,
      .sampling_time = (float)kChassisControlPeriodMs * 0.001f,
      .is_antiwindup_enabled = true,
      .output_max = 14.6484375f,
      .integral_max = 2.5516f,
  };
  for (uint8_t i = 0U; i < (uint8_t)kChassisMotorCount; i++) {
    DjiMotorInit(&g_chassis_app.wheel[i], kDjiMotorM3508, kDjiMotorModeSpeed,
                 &m3508_speed_pid, NULL);
  }

  // 达妙 DM4310（DM-J4310-2EC）：实读 CAN ID 3 / 主机 ID 0x13，速度模式。
  // 电机侧（达妙上位机）也必须保持同样的 ID，否则收不到反馈。
  DmMotorInit(&g_chassis_app.yaw, kDmMotorTypeJ4310, kDmMotorModeVelocity,
              (uint32_t)kChassisYawMotorId, (uint32_t)kChassisYawMasterId);
  g_chassis_app.yaw.state.given_omega = 0.0f;

  YawEncoderConfig yaw_encoder_config = {
      .position_max = g_chassis_app.yaw.limits.position_max,
      .zero_angle = kChassisYawEncoderZeroAngleRad,
      .direction = kChassisYawEncoderDirectionSign,
      .reduction_ratio = kChassisYawEncoderReductionRatio,
      .max_gap_ms = (uint32_t)kChassisYawEncoderMaxGapMs,
  };
  YawEncoderInit(&g_chassis_app.yaw_encoder, &yaw_encoder_config);
}

// 通过达妙参数协议把 CTRL_MODE (RID 0x0A) 写成 3=速度模式并存储。
// 写参数：ID 0x7FF, D[0..1]=CAN ID(LE), D[2]=0x55, D[3]=RID, D[4..7]=int(LE)；
// 存储：ID 0x7FF, D[2]=0xAA, D[3]=0x01（只有电机失能时有效）。
static void ChassisYawSetVelocityMode(void) {
  uint8_t tx_data[kChassisCanDataLength];
  DmMotorPackDisable(&g_chassis_app.yaw, tx_data);
  FdcanTransmit(&hfdcan1, tx_data, (uint32_t)kChassisCanDataLength,
                DmMotorTxId(&g_chassis_app.yaw));

  memset(tx_data, 0, sizeof(tx_data));
  tx_data[0] = (uint8_t)kChassisYawMotorId;
  tx_data[1] = 0U;
  tx_data[2] = 0x55U;
  tx_data[3] = 0x0AU; // RID_CTRL_MODE
  tx_data[4] = 3U;    // 3 = 速度模式
  FdcanTransmit(&hfdcan1, tx_data, (uint32_t)kChassisCanDataLength, 0x7FFU);

  memset(tx_data, 0, sizeof(tx_data));
  tx_data[0] = (uint8_t)kChassisYawMotorId;
  tx_data[1] = 0U;
  tx_data[2] = 0xAAU; // 存储参数到 flash
  tx_data[3] = 0x01U;
  FdcanTransmit(&hfdcan1, tx_data, (uint32_t)kChassisCanDataLength, 0x7FFU);
}

// ============================================================================
// 达妙 yaw：使能维护与速度帧
// ============================================================================
// 仅在失能或反馈丢失时每 100 ms 重试；故障不自动恢复。
// 现象对照：只发一次使能时，遇到"电机启动比板子慢"或那帧丢仲裁，yaw 会一直没劲。
static void ChassisYawKeepEnabled(void) {
  uint32_t now = osKernelGetTickCount();
  if (g_chassis_app.yaw_fault_latched ||
      g_chassis_app.yaw.state.error_code >= 8U) {
    return;
  }
  bool feedback_alive = g_chassis_app.yaw_last_rx_tick != 0U &&
      (uint32_t)(now - g_chassis_app.yaw_last_rx_tick) <=
          (uint32_t)kChassisDmFeedbackTimeoutMs;
  if (feedback_alive && g_chassis_app.yaw.state.error_code == 1U) {
    return;  // already running: never flood the driver with enable commands
  }
  if ((uint32_t)(now - g_chassis_app.yaw_reenable_tick) <
      (uint32_t)kChassisDmEnableRetryPeriodMs) {
    return;
  }
  // Clear the driver's last velocity BEFORE re-enabling, not afterwards.
  uint8_t tx_data[kChassisCanDataLength] = {0};
  g_chassis_app.yaw.state.given_omega = 0.0f;
  DmMotorPackVelocity(&g_chassis_app.yaw, tx_data);
  FdcanTransmit(&hfdcan1, tx_data, (uint32_t)kChassisCanDataLength,
                DmMotorTxId(&g_chassis_app.yaw));
  DmMotorPackEnable(&g_chassis_app.yaw, tx_data);
  FdcanTransmit(&hfdcan1, tx_data, (uint32_t)kChassisCanDataLength,
                DmMotorTxId(&g_chassis_app.yaw));
  g_chassis_app.yaw_reenable_tick = now;
}

// 下发已经完成世界系 -> 关节系换算、符号处理和斜率限制的速度目标。
static void ChassisYawTransmit(void) {
  uint8_t tx_data[kChassisCanDataLength] = {0};
  uint32_t last_rx = g_chassis_app.yaw_last_rx_tick;
  if (last_rx == 0U || (uint32_t)(osKernelGetTickCount() - last_rx) >
          (uint32_t)kChassisDmFeedbackTimeoutMs ||
      g_chassis_app.yaw.state.error_code != 1U ||
      g_chassis_app.yaw_fault_latched ||
      !isfinite(g_chassis_app.yaw.state.given_omega)) {
    g_chassis_app.yaw.state.given_omega = 0.0f;
  }
  DmMotorPackVelocity(&g_chassis_app.yaw, tx_data);
  FdcanTransmit(&hfdcan1, tx_data, (uint32_t)kChassisCanDataLength,
                DmMotorTxId(&g_chassis_app.yaw));
}

// ============================================================================
// BMI088：仅供底盘平移坐标读取与恒温，不做运动判稳/标定等待
// ============================================================================
static void ChassisInitImu(void) {
  g_chassis_app.imu_status = Bmi088Init(&g_bmi088, &hspi2);
  if (g_chassis_app.imu_status == kBmi088NoError) {
    Bmi088HeaterInit(&g_bmi088, &htim3, TIM_CHANNEL_4,
                     &g_chassis_imu_heater_pid,
                     kChassisImuHeaterTargetTemperatureC);
  }
  g_chassis_app.imu_ready = g_chassis_app.imu_status == kBmi088NoError;
  g_chassis_app.imu_last_tick = osKernelGetTickCount();
}


// 每 2 ms 调用一次（安全模式下也调用）：
//   1) 维护 control_dt（轮速斜坡用）；
//   2) 更新 IMU / 加热，积分航向。不在运行时吞掉真实旋转去学习偏置。
// 安全模式下也更新航向，保证恢复使能后场坐标旋转仍然连续。
static void ChassisImuUpdate(void) {
  uint32_t now = osKernelGetTickCount();
  uint32_t elapsed_ms = now - g_chassis_app.imu_last_tick;
  g_chassis_app.imu_last_tick = now;
  g_chassis_app.control_dt = (float)elapsed_ms * 0.001f;

  // Read only for chassis translation coordinates; no calibration rejection.
  // None of these IMU fields are prerequisites for manual Yaw movement.
  g_chassis_app.imu_status = Bmi088Update(&g_bmi088);
  g_chassis_app.imu_ready = g_chassis_app.imu_status == kBmi088NoError;
  if (!g_chassis_app.imu_ready) {
    g_chassis_app.yaw_rate = 0.0f;
    Bmi088HeaterPause(&g_bmi088);
    return;
  }
  if (g_bmi088.is_heater_enabled) (void)Bmi088HeaterControl(&g_bmi088);
  g_chassis_app.yaw_rate = kChassisImuYawRateSign *
      g_bmi088.corrected_gyro[kChassisImuGyroZAxis];
  g_chassis_app.yaw_angle = remainderf(g_chassis_app.yaw_angle +
      g_chassis_app.yaw_rate * g_chassis_app.control_dt, 6.28318530718f);
}


// ============================================================================
// 底盘控制
// ============================================================================
// 链路离线 / 未使能：四轮给零电流并立即下发零帧，同时清掉速度环积分，
// 避免恢复使能时残余积分让轮子抽一下。
static void ChassisStop(void) {
  for (uint8_t i = 0U; i < (uint8_t)kChassisMotorCount; i++) {
    g_chassis_app.wheel[i].state.given_omega = 0.0f;
    g_chassis_app.wheel[i].state.given_current = 0.0f;
    g_chassis_app.wheel[i].state.speed_loop.error_sum = 0.0f;
  }

  uint8_t tx_data[kChassisCanDataLength] = {0};
  FdcanTransmit(&hfdcan3, tx_data, (uint32_t)kChassisCanDataLength,
                (uint32_t)kChassisWheelCommandId);

  // 0x100 是整车许可，即使同一拍收到了有效 0x101，也必须停车。
  g_chassis_app.yaw.state.given_omega = 0.0f;
  ChassisYawTransmit();
}

// 停车位把速度环积分清零：只在"这一路本来就要停"且轮子已经基本停住时清，
// 行驶中和刹停的高速段不受影响（那段正是要靠积分出力刹车）。
static void ChassisClearIntegralAtStop(
    const float target[kChassisMotorCount]) {
  for (uint8_t i = 0U; i < (uint8_t)kChassisMotorCount; i++) {
    if (fabsf(target[i]) > kChassisStopTargetRadps) {
      continue;
    }
    if (fabsf(g_chassis_app.wheel[i].state.omega) >
        kChassisStopOmegaBandRadps) {
      continue;
    }
    g_chassis_app.wheel[i].state.speed_loop.error_sum = 0.0f;
  }
}

// 给四个轮速参考加斜率限制，避免停车/换向时的阶跃让轮子冲过零点。
// dt 取整车主循环实测周期，第一拍或异常值退回配置周期。
static void ChassisRampWheelOmega(const float target[kChassisMotorCount]) {
  float dt = g_chassis_app.control_dt;
  if (!(dt > 0.0f) || dt > 0.05f) {
    dt = (float)kChassisControlPeriodMs * 0.001f;
  }
  const float step = kChassisWheelRampRadps2 * dt;
  for (uint8_t i = 0U; i < (uint8_t)kChassisMotorCount; i++) {
    float current = g_chassis_app.wheel[i].state.given_omega;
    float delta = ChassisClamp(target[i] - current, -step, step);
    g_chassis_app.wheel[i].state.given_omega = current + delta;
  }
}

// 原子读取大 Yaw 编码器展开后的云台相对底盘航向角（rad，逆时针为正）。
static bool ChassisGetYawEncoderRelativeAngle(float *angle_out) {
  if (angle_out == NULL) {
    return false;
  }
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  uint32_t now = osKernelGetTickCount();
  bool fault_latched = g_chassis_app.yaw_fault_latched;
  bool fresh = YawEncoderIsFresh(&g_chassis_app.yaw_encoder, now,
                                 (uint32_t)kChassisDmFeedbackTimeoutMs);
  float angle = g_chassis_app.yaw_encoder.relative_angle;
  if (primask == 0U) {
    __enable_irq();
  }
  if (fault_latched || !fresh || !isfinite(angle)) {
    *angle_out = 0.0f;
    return false;
  }
  *angle_out = angle;
  return true;
}

// 归一化 vx/vy/wz -> 云台系(编码器)或场地系(IMU)或车体系 -> 正交轮轮速目标 -> 速度环 -> 0x200。
// 按显式坐标系标志处理平移；不能按本板传感器就绪与否自行猜测输入坐标系。
static void ChassisControl(const ChassisCommand *cmd) {
  float cmd_vx = ChassisClamp(cmd->vx, -1.0f, 1.0f) * kChassisMaxVxMps;
  float cmd_vy = ChassisClamp(cmd->vy, -1.0f, 1.0f) * kChassisMaxVyMps;
  float wz = ChassisClamp(cmd->wz, -1.0f, 1.0f) * kChassisMaxOmegaRadps;

  // wz 不含小陀螺偏置，由底盘板叠加后重新限幅。
  if (cmd->auto_spin) {
    wz = ChassisClamp(wz + kChassisAutoSpinOmegaRadps, -kChassisMaxOmegaRadps,
                      kChassisMaxOmegaRadps);
  }

  float vx = cmd_vx;
  float vy = cmd_vy;
  if (cmd->gimbal_relative) {
    float yaw_rel = 0.0f;
    if (ChassisGetYawEncoderRelativeAngle(&yaw_rel)) {
      float cos_yaw = cosf(yaw_rel);
      float sin_yaw = sinf(yaw_rel);
      vx = cos_yaw * cmd_vx - sin_yaw * cmd_vy;
      vy = sin_yaw * cmd_vx + cos_yaw * cmd_vy;
    }
  } else if (cmd->field_relative) {
    if (g_chassis_app.imu_ready) {
      float yaw = g_chassis_app.yaw_angle;
      float cos_yaw = cosf(yaw);
      float sin_yaw = sinf(yaw);
      vx = cos_yaw * cmd_vx + sin_yaw * cmd_vy;
      vy = -sin_yaw * cmd_vx + cos_yaw * cmd_vy;
    } else {
      vx = 0.0f;
      vy = 0.0f;
    }
  }

  float rotation_speed = wz * kChassisRadiusM;
  float target_omega[kChassisMotorCount];
  target_omega[0] =
      (-0.707f * vx + 0.707f * vy + rotation_speed) / kChassisWheelRadiusM;
  target_omega[1] =
      (-0.707f * vx - 0.707f * vy + rotation_speed) / kChassisWheelRadiusM;
  target_omega[2] =
      (0.707f * vx - 0.707f * vy + rotation_speed) / kChassisWheelRadiusM;
  target_omega[3] =
      (0.707f * vx + 0.707f * vy + rotation_speed) / kChassisWheelRadiusM;

  // 先按"目标"清停车积分，再对同一目标做斜坡。
  ChassisClearIntegralAtStop(target_omega);
  ChassisRampWheelOmega(target_omega);

  for (uint8_t i = 0U; i < (uint8_t)kChassisMotorCount; i++) {
    DjiMotorCurrentCalculate(&g_chassis_app.wheel[i]);
    g_chassis_app.wheel[i].state.given_current *=
        kChassisNoRefereeCurrentScale;
  }

  uint8_t tx_data[kChassisCanDataLength] = {0};
  ChassisPackWheelCurrents(tx_data);
  FdcanTransmit(&hfdcan3, tx_data, (uint32_t)kChassisCanDataLength,
                (uint32_t)kChassisWheelCommandId);

  ChassisYawTransmit();
}

// ============================================================================
// 任务实现
// ============================================================================
/**
 * @brief 初始化底盘任务（2 ms）
 * @note  任务上下文：调度器已运行，可以安全调用 osKernelGetTickCount()
 *        和启动 FDCAN 接收中断。
 */
uint32_t ChassisTaskInit(void) {
  memset(&g_chassis_app, 0, sizeof(g_chassis_app));

  ChassisInitMotors();

  // FDCAN1（yaw）与 FDCAN3（M3508）；FDCAN2 归板间链路所有。
  FdcanInit(&hfdcan3, ChassisWheelRxCallback);
  FdcanInit(&hfdcan1, ChassisYawRxCallback);
  if (kChassisYawSetVelocityMode != 0U) {
    ChassisYawSetVelocityMode();
    osDelay(50U); // 等参数写入/存储完成
  }

  // Driver startup is independent of IMU/link/Pitch readiness. Clear the saved
  // velocity before 0xFC and make the first attempt immediate, even at tick 0.
  g_chassis_app.yaw_reenable_tick = osKernelGetTickCount() -
      (uint32_t)kChassisDmEnableRetryPeriodMs;
  ChassisYawKeepEnabled();

  // FDCAN2：经典 CAN 链路，收发、超时、seq/DLC/版本检查都在这里注册。
  ChassisLinkInit();

  // 初始化 BMI088 和加热，仅用于底盘平移坐标；无运动判稳或标定等待。
  ChassisInitImu();

  return (uint32_t)kChassisControlPeriodMs;
}

/**
 * @brief 底盘周期：从板间链路取指令，离线/未使能则安全停车
 */
void ChassisTaskLoop(void) {
  // Keep the driver enabled even with no command, no IMU, or folded Pitch.
  // The control path below still sends JOINT ZERO without motion permission.
  ChassisYawKeepEnabled();

  // IMU 每拍都更新（安全模式也更新）：航向连续、加热不停，
  // 同时维护轮速斜坡用的 control_dt。
  ChassisImuUpdate();

  ChassisCommand cmd;
  if (!ChassisLinkGetCommand(&cmd) || !cmd.enable) {
    ChassisStop();
    return;
  }

  // Direct joint velocity: no IMU input, private Yaw permission, or handshake.
  ChassisYawCommand yaw_cmd = {0};
  float rate = ChassisLinkGetYawCommand(&yaw_cmd) ? yaw_cmd.yaw_rate : 0.0f;
  uint32_t now = osKernelGetTickCount();
  bool motor_ready = g_chassis_app.yaw_last_rx_tick != 0U &&
      (uint32_t)(now - g_chassis_app.yaw_last_rx_tick) <=
          (uint32_t)kChassisDmFeedbackTimeoutMs &&
      g_chassis_app.yaw.state.error_code == 1U &&
      !g_chassis_app.yaw_fault_latched;
  // Keep the existing physical bounds; an explicit zero stops immediately.
  g_chassis_app.yaw.state.given_omega = rate == 0.0f ? 0.0f : YawJointVelocity(
      g_chassis_app.yaw.state.given_omega, rate, 0.0f,
      kChassisYawDirectionSign, kChassisYawMaxRadps, kChassisYawMaxAccelRadps2,
      (float)kChassisControlPeriodMs * 0.001f, motor_ready);
  ChassisControl(&cmd);
}

/**
 * @brief 初始化管理任务（10 ms）
 */
uint32_t ManagerTaskInit(void) {
  return (uint32_t)kChassisManagerPeriodMs;
}

/**
 * @brief 管理周期：100 ms 超时清零 + 100 Hz 回传 0x110 / 0x111 / 0x112
 */
void ManagerTaskLoop(void) {
  // 超过 100 ms 收不到合法指令时撤运动许可；驱动仍保持零速使能。
  ChassisLinkUpdate();

  float wheel_omega[kChassisMotorCount];
  uint8_t temperature[kChassisMotorCount];
  for (uint8_t i = 0U; i < (uint8_t)kChassisMotorCount; i++) {
    wheel_omega[i] = g_chassis_app.wheel[i].state.omega;
    temperature[i] =
        ChassisTemperatureToU8(g_chassis_app.wheel[i].state.temperature);
  }

  // link_online/error_code 描述本板对最近指令帧的判断（协议 §2.3）。
  bool link_online = ChassisLinkIsOnline();
  uint8_t error_code =
      link_online ? 0U : (uint8_t)kChassisLinkErrorCommandTimeout;

  ChassisLinkSendFeedback(wheel_omega, temperature, link_online, error_code);

  // 0x112：yaw 电机遥测 + IMU 就绪位（云台板用它选择编码器/IMU/车体系）。
  ChassisYawFeedback yaw_feedback = {0};
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  yaw_feedback.angle = g_chassis_app.yaw.state.angle;
  yaw_feedback.omega = g_chassis_app.yaw.state.omega;
  yaw_feedback.error_code = g_chassis_app.yaw.state.error_code;
  yaw_feedback.temperature =
      ChassisTemperatureToU8(g_chassis_app.yaw.state.temperature_mos);
  yaw_feedback.fault_latched = g_chassis_app.yaw_fault_latched;
  uint32_t yaw_last_rx = g_chassis_app.yaw_last_rx_tick;
  if (primask == 0U) {
    __enable_irq();
  }
  yaw_feedback.chassis_imu_ready = g_chassis_app.imu_ready;

  uint32_t now = osKernelGetTickCount();
  yaw_feedback.motor_feedback_online =
      yaw_last_rx != 0U &&
      (uint32_t)(now - yaw_last_rx) <= (uint32_t)kChassisDmFeedbackTimeoutMs;

  ChassisLinkSendYawFeedback(&yaw_feedback,
      ChassisLinkIsYawOnline() && ChassisLinkIsOnline());
}
