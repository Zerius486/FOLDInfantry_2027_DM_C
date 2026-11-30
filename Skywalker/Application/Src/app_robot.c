/**
 * @file app_robot.c
 * @brief 底盘板（FOLDInfantry_2027_DM_C，STM32H723 喵板）业务实现
 * @attention
 * 本工程是双板方案里的**底盘板**：
 *   - 云台板（FOLDInfantry_2027_DM_G）解析 DT7，把归一化的 vx/vy/wz、
 *     使能位和小陀螺位打成 0x100，经 FDCAN3 发给本板；
 *   - 本板跑完整底盘算法，回传 0x110（四轮转速）和 0x111（轮温/链路状态）。
 *
 * 总线分工（与 docs/chassis_link_protocol.md、任务要求一致）：
 *   FDCAN1 —— 4×M3508：反馈 0x201–0x204，控制 0x200（ID1–4 对应 slot0–3）；
 *   FDCAN2 —— 达妙 YAW DM4310（DM-J4310-2EC）：实读 CAN ID 3 / 主机 ID 0x13，
 *             速度模式，发送 ID = 0x200 + 3 = 0x203；
 *   FDCAN3 —— 板间链路，由 app_chassis_link.c 独占，本文件不碰。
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
 * 底盘板板载 BMI088（SPI2）负责车体航向：0x100 里的 vx/vy 是云台板旋到
 * 场地系后的值，本板用自身航向旋到车体系；IMU 失效时退化为车头相对，并把
 * 0x112 的 imu_ready 位置 0，云台板会同步停止旋转。陀螺零偏在静止时在线
 * 自学，加热片走 TIM3_CH4。
 *
 * 帧格式、ID、定标、超时全部在 app_chassis_link.c/h 内实现，本文件不重复实现。
 */

#include "app_task.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "app_chassis_link.h"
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

  // FDCAN1：M3508 反馈 0x201–0x204，控制帧 0x200（ID1–4 占 slot0–3）。
  kChassisWheelFeedbackIdBase = 0x201U,
  kChassisWheelCommandId = 0x200U,

  // FDCAN2：达妙 yaw。2026-11-26 实读：CAN ID = 3，Master ID = 0x13
  // （反馈帧 CAN ID 0x13、D[0]=0xD3 → 电机 ID 3）。控制 ID = 0x200 + 3 = 0x203。
  kChassisYawMotorId = 0x03U,
  kChassisYawMasterId = 0x13U,

  // 达妙电机上电后必须收到 0xFC 使能帧才进入电机模式；通讯丢失或重新上电
  // 后会自己退出，所以启动窗口内持续补发、反馈丢失后按周期补发。
  kChassisDmEnableBootWindowMs = 1000,
  kChassisDmEnableRetryPeriodMs = 100,
  kChassisDmFeedbackTimeoutMs = 500,
};

// 归一化指令 [-1,1] 的量程换算。与云台板发送端约定一致。
static const float kChassisMaxVxMps = 5.0f;
static const float kChassisMaxVyMps = 5.0f;
static const float kChassisMaxOmegaRadps = 10.0f;
// 小陀螺偏置由底盘板叠加（0x100 的 wz 不含该偏置）。
static const float kChassisAutoSpinOmegaRadps = 4.0f;
// 0x101 的 yaw 指令是云台板闭环后的关节角速度（rad/s）；本板按协议
// 建议再加一道 ±5 rad/s 硬限幅，防止链路异常值直接打到电机。
static const float kChassisYawMaxRadps = 5.0f;

// yaw 电机方向：实车确认 +1 rad/s 指令的转向；反了就改成 -1.0f。
static const float kChassisYawDirectionSign = -1.0f;

// ===== 临时台架模式：首次确认 DM4310（默认 1，测完必须改回 0）=====
// 不接云台板、不依赖 0x101，直接给 ±1 rad/s：+1 两秒、-1 两秒、停一秒。
enum { kChassisYawBenchMode = 0 };
static const float kChassisYawBenchRadps = 1.0f;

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

// 陀螺零偏在线估计（治"车自己慢慢转"）：上电标定只采一瞬间，若那一刻
// 板子被碰/在动，零偏会永久偏；静止时用轮速反馈当判据慢慢自学残差。
static const float kChassisGyroBiasLearnAlpha = 0.005f;   // 2ms 一拍 -> 约 0.4s
static const float kChassisGyroBiasIdleOmegaRadps = 1.0f; // 轮速超过它算"在动"
static const float kChassisGyroBiasMotionLimitRadps = 2.0f; // 陀螺明显在转就不学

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
  uint32_t yaw_last_rx_tick;      // 最近一次收到 yaw 反馈（0 = 从未收到）
  uint32_t yaw_enable_start_tick; // 初始化时刻，启动窗口内补发使能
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

static float ChassisWrapPi(float angle) {
  while (angle > (float)M_PI) {
    angle -= 2.0f * (float)M_PI;
  }
  while (angle < -(float)M_PI) {
    angle += 2.0f * (float)M_PI;
  }
  return angle;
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
// FDCAN1：0x201–0x204 -> M3508 反馈。
static void ChassisFdcan1RxCallback(uint32_t std_id, uint8_t *rx_buffer) {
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

// FDCAN2：达妙 yaw 反馈帧 = 主机 ID 0x13（同时接受 CAN ID 3，便于台架回环）。
static void ChassisFdcan2RxCallback(uint32_t std_id, uint8_t *rx_buffer) {
  if (rx_buffer == NULL) {
    return;
  }
  if (std_id == g_chassis_app.yaw.state.master_id ||
      std_id == g_chassis_app.yaw.state.id) {
    DmMotorUpdate(&g_chassis_app.yaw, rx_buffer);
    g_chassis_app.yaw_last_rx_tick = osKernelGetTickCount();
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
}

// 通过达妙参数协议把 CTRL_MODE (RID 0x0A) 写成 3=速度模式并存储。
// 写参数：ID 0x7FF, D[0..1]=CAN ID(LE), D[2]=0x55, D[3]=RID, D[4..7]=int(LE)；
// 存储：ID 0x7FF, D[2]=0xAA, D[3]=0x01（只有电机失能时有效）。
static void ChassisYawSetVelocityMode(void) {
  uint8_t tx_data[kChassisCanDataLength];
  DmMotorPackDisable(&g_chassis_app.yaw, tx_data);
  FdcanTransmit(&hfdcan2, tx_data, (uint32_t)kChassisCanDataLength,
                DmMotorTxId(&g_chassis_app.yaw));

  memset(tx_data, 0, sizeof(tx_data));
  tx_data[0] = (uint8_t)kChassisYawMotorId;
  tx_data[1] = 0U;
  tx_data[2] = 0x55U;
  tx_data[3] = 0x0AU; // RID_CTRL_MODE
  tx_data[4] = 3U;    // 3 = 速度模式
  FdcanTransmit(&hfdcan2, tx_data, (uint32_t)kChassisCanDataLength, 0x7FFU);

  memset(tx_data, 0, sizeof(tx_data));
  tx_data[0] = (uint8_t)kChassisYawMotorId;
  tx_data[1] = 0U;
  tx_data[2] = 0xAAU; // 存储参数到 flash
  tx_data[3] = 0x01U;
  FdcanTransmit(&hfdcan2, tx_data, (uint32_t)kChassisCanDataLength, 0x7FFU);
}

// ============================================================================
// 达妙 yaw：使能维护与速度帧
// ============================================================================
// 上电后启动窗口内每拍补发使能帧；反馈丢失超过 500 ms 后每 100 ms 补发一次。
// 现象对照：只发一次使能时，遇到"电机启动比板子慢"或那帧丢仲裁，yaw 会一直没劲。
static void ChassisYawKeepEnabled(void) {
  uint32_t now = osKernelGetTickCount();
  bool in_boot_window =
      (uint32_t)(now - g_chassis_app.yaw_enable_start_tick) <=
      (uint32_t)kChassisDmEnableBootWindowMs;
  bool feedback_lost =
      g_chassis_app.yaw_last_rx_tick == 0U ||
      (uint32_t)(now - g_chassis_app.yaw_last_rx_tick) >
          (uint32_t)kChassisDmFeedbackTimeoutMs;
  bool retry_due = (uint32_t)(now - g_chassis_app.yaw_reenable_tick) >=
                   (uint32_t)kChassisDmEnableRetryPeriodMs;
  // 达妙 ERR=0 表示失能（不是故障）；即使 CAN 反馈正常也要周期补 0xFC。
  bool motor_disabled = g_chassis_app.yaw.state.error_code == 0U;

  if (!in_boot_window && !(feedback_lost && retry_due) &&
      !(motor_disabled && retry_due)) {
    return;
  }

  uint8_t tx_data[kChassisCanDataLength] = {0};
  DmMotorPackEnable(&g_chassis_app.yaw, tx_data);
  FdcanTransmit(&hfdcan2, tx_data, (uint32_t)kChassisCanDataLength,
                DmMotorTxId(&g_chassis_app.yaw));
  g_chassis_app.yaw_reenable_tick = now;
}

// 速度模式下发 yaw 目标：0x101 在线且使能时由云台板闭环给出关节角速度，
// 否则目标置 0（速度模式下即停车/保持）。
static void ChassisYawTransmit(void) {
  uint8_t tx_data[kChassisCanDataLength] = {0};
  DmMotorPackVelocity(&g_chassis_app.yaw, tx_data);
  FdcanTransmit(&hfdcan2, tx_data, (uint32_t)kChassisCanDataLength,
                DmMotorTxId(&g_chassis_app.yaw));
}

// 达妙 ERR：0=失能，1=使能正常，8..E 才是故障（8 超压/9 欠压/A 过流/
// B MOS 过温/C 线圈过温/D 通讯丢失/E 过载）。只有故障才发 0xFB 清错。
static void ChassisYawClearErrorIfNeeded(void) {
  if (g_chassis_app.yaw.state.error_code < 8U) {
    return;
  }
  static uint32_t last_clear_tick;
  uint32_t now = osKernelGetTickCount();
  if ((uint32_t)(now - last_clear_tick) < 100U) {
    return;
  }
  last_clear_tick = now;
  uint8_t tx_data[kChassisCanDataLength] = {0};
  DmMotorPackClearError(&g_chassis_app.yaw, tx_data);
  FdcanTransmit(&hfdcan2, tx_data, (uint32_t)kChassisCanDataLength,
                DmMotorTxId(&g_chassis_app.yaw));
  // 清错后补一帧使能：错误期间发的 0xFC 可能被电机拒绝，需要重新进入电机模式。
  DmMotorPackEnable(&g_chassis_app.yaw, tx_data);
  FdcanTransmit(&hfdcan2, tx_data, (uint32_t)kChassisCanDataLength,
                DmMotorTxId(&g_chassis_app.yaw));
}

// ============================================================================
// BMI088：航向、零偏自学与恒温
// ============================================================================
static void ChassisInitImu(void) {
  g_chassis_app.imu_status = Bmi088Init(&g_bmi088, &hspi2);
  if (g_chassis_app.imu_status == kBmi088NoError) {
    Bmi088HeaterInit(&g_bmi088, &htim3, TIM_CHANNEL_4,
                     &g_chassis_imu_heater_pid,
                     kChassisImuHeaterTargetTemperatureC);
    // 上电标定要求车体静止；失败时 imu_ready 保持 false，底盘退化为车头相对。
    g_chassis_app.imu_status =
        Bmi088CalibrateGyroOffset(&g_bmi088, 300U, 1U);
    g_chassis_app.imu_ready =
        g_chassis_app.imu_status == kBmi088NoError;
  }
  g_chassis_app.imu_last_tick = osKernelGetTickCount();
}

// 静止时慢速学习陀螺零偏：轮子反馈为 0、陀螺读数不像真在转时，
// 把残差按 alpha 补回 gyro_offset，几十毫秒到一秒内自愈。
static void ChassisGyroBiasLearn(void) {
  if (!g_bmi088.is_inited) {
    return;
  }
  for (uint8_t i = 0U; i < (uint8_t)kChassisMotorCount; i++) {
    if (fabsf(g_chassis_app.wheel[i].state.omega) >
        kChassisGyroBiasIdleOmegaRadps) {
      return;
    }
  }
  for (uint8_t i = 0U; i < 3U; i++) {
    if (fabsf(g_bmi088.gyro[i]) > kChassisGyroBiasMotionLimitRadps) {
      return;
    }
  }
  for (uint8_t i = 0U; i < 3U; i++) {
    g_bmi088.gyro_offset[i] += kChassisGyroBiasLearnAlpha * g_bmi088.gyro[i];
  }
  g_bmi088.is_gyro_offset_inited = true;
}

// 每 2 ms 调用一次（安全模式下也调用）：
//   1) 维护 control_dt（轮速斜坡用）；
//   2) 更新 IMU / 加热，积分航向，静止时学零偏。
// 安全模式下也更新航向，保证恢复使能后场坐标旋转仍然连续。
static void ChassisImuUpdate(void) {
  uint32_t now = osKernelGetTickCount();
  uint32_t elapsed_ms = now - g_chassis_app.imu_last_tick;
  g_chassis_app.imu_last_tick = now;
  g_chassis_app.control_dt = (float)elapsed_ms * 0.001f;

  if (!g_chassis_app.imu_ready) {
    return;
  }

  Bmi088Status status = Bmi088Update(&g_bmi088);
  if (g_bmi088.is_heater_enabled) {
    (void)Bmi088HeaterControl(&g_bmi088);
  }
  g_chassis_app.imu_status = status;
  if (status != kBmi088NoError) {
    g_chassis_app.imu_ready = false;
    g_chassis_app.yaw_rate = 0.0f;
    return;
  }

  ChassisGyroBiasLearn();

  float yaw_rate =
      kChassisImuYawRateSign * g_bmi088.corrected_gyro[kChassisImuGyroZAxis];
  g_chassis_app.yaw_rate = yaw_rate;
  g_chassis_app.yaw_angle = ChassisWrapPi(
      g_chassis_app.yaw_angle + yaw_rate * (float)elapsed_ms * 0.001f);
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
  FdcanTransmit(&hfdcan1, tx_data, (uint32_t)kChassisCanDataLength,
                (uint32_t)kChassisWheelCommandId);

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

// 归一化 vx/vy/wz -> 场坐标 -> 车体系 -> 正交轮轮速目标 -> 速度环 -> 0x200。
// IMU 就绪时按车体航向旋转（摇杆"前"始终是场地前）；IMU 失效时退化为车头相对。
static void ChassisControl(const ChassisCommand *cmd) {
  float field_vx = ChassisClamp(cmd->vx, -1.0f, 1.0f) * kChassisMaxVxMps;
  float field_vy = ChassisClamp(cmd->vy, -1.0f, 1.0f) * kChassisMaxVyMps;
  float wz = ChassisClamp(cmd->wz, -1.0f, 1.0f) * kChassisMaxOmegaRadps;

  // wz 不含小陀螺偏置，由底盘板叠加后重新限幅。
  if (cmd->auto_spin) {
    wz = ChassisClamp(wz + kChassisAutoSpinOmegaRadps, -kChassisMaxOmegaRadps,
                      kChassisMaxOmegaRadps);
  }

  float yaw = g_chassis_app.imu_ready ? g_chassis_app.yaw_angle : 0.0f;
  float cos_yaw = cosf(yaw);
  float sin_yaw = sinf(yaw);
  float vx = cos_yaw * field_vx + sin_yaw * field_vy;
  float vy = -sin_yaw * field_vx + cos_yaw * field_vy;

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
  FdcanTransmit(&hfdcan1, tx_data, (uint32_t)kChassisCanDataLength,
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

  // FDCAN1（M3508）与 FDCAN2（yaw）；FDCAN3 归板间链路所有。
  FdcanInit(&hfdcan1, ChassisFdcan1RxCallback);
  FdcanInit(&hfdcan2, ChassisFdcan2RxCallback);
  if (kChassisYawSetVelocityMode != 0U) {
    ChassisYawSetVelocityMode();
    osDelay(50U); // 等参数写入/存储完成
  }

  // FDCAN3：经典 CAN 链路，收发、超时、seq/DLC/版本检查都在这里注册。
  ChassisLinkInit();

  // BMI088（SPI2 + TIM3_CH4 加热）：会阻塞约 300 ms 做上电零偏标定，
  // 放在链路启动之后，标定期间链路仍在接收 0x100。
  ChassisInitImu();

  g_chassis_app.yaw_enable_start_tick = osKernelGetTickCount();
  g_chassis_app.yaw_reenable_tick = 0U;
  ChassisYawKeepEnabled(); // 立即补发第一帧使能

  return (uint32_t)kChassisControlPeriodMs;
}

/**
 * @brief 底盘周期：从板间链路取指令，离线/未使能则安全停车
 */
void ChassisTaskLoop(void) {
  // IMU 每拍都更新（安全模式也更新）：航向连续、加热不停、静止时学零偏，
  // 同时维护轮速斜坡用的 control_dt。
  ChassisImuUpdate();

  // yaw 目标：台架模式直接给 ±1 rad/s；正常模式跟 0x101。
  if (kChassisYawBenchMode != 0U) {
    // 使能由 ChassisYawKeepEnabled() 负责（ERR=0 失能时周期补 0xFC）。
    uint32_t t = osKernelGetTickCount() % 5000U;
    float target = (t < 2000U) ? kChassisYawBenchRadps
                   : (t < 4000U) ? -kChassisYawBenchRadps : 0.0f;
    g_chassis_app.yaw.state.given_omega = kChassisYawDirectionSign * target;
  } else {
    // 0x101：yaw 关节角速度由云台板闭环给出，本板只做 DM4310 速度模式下发。
    // 0x101 有独立的 100 ms 超时；离线或未使能时目标置 0。
    ChassisYawCommand yaw_cmd;
    bool yaw_online = ChassisLinkGetYawCommand(&yaw_cmd);
    if (yaw_online && yaw_cmd.enable) {
      g_chassis_app.yaw.state.given_omega =
          kChassisYawDirectionSign *
          ChassisClamp(yaw_cmd.yaw_rate, -kChassisYawMaxRadps,
                       kChassisYawMaxRadps);
    } else {
      g_chassis_app.yaw.state.given_omega = 0.0f;
    }
  }

  ChassisCommand cmd;
  bool online = ChassisLinkGetCommand(&cmd);

  // 达妙 yaw 的使能维护与错误清除与 0x100 链路无关，每拍都保持。
  ChassisYawKeepEnabled();
  ChassisYawClearErrorIfNeeded();

  if (!online || !cmd.enable) {
    ChassisStop();
    return;
  }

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
  // 超过 100 ms 收不到合法 0x100 / 0x101 时清零指令、撤使能。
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

  // 0x112：yaw 电机遥测 + IMU 就绪位（云台板用它决定 0x100 是否做场地系旋转）。
  ChassisYawFeedback yaw_feedback = {0};
  yaw_feedback.angle = g_chassis_app.yaw.state.angle;
  yaw_feedback.omega = g_chassis_app.yaw.state.omega;
  yaw_feedback.error_code = g_chassis_app.yaw.state.error_code;
  yaw_feedback.temperature =
      ChassisTemperatureToU8(g_chassis_app.yaw.state.temperature_mos);
  yaw_feedback.chassis_imu_ready = g_chassis_app.imu_ready;

  uint32_t now = osKernelGetTickCount();
  uint32_t yaw_last_rx = g_chassis_app.yaw_last_rx_tick;
  yaw_feedback.motor_feedback_online =
      yaw_last_rx != 0U &&
      (uint32_t)(now - yaw_last_rx) <= (uint32_t)kChassisDmFeedbackTimeoutMs;

  ChassisLinkSendYawFeedback(&yaw_feedback, ChassisLinkIsYawOnline());
}
