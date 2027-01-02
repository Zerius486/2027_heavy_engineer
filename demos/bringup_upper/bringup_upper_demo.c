/**
 * @file bringup_upper_demo.c
 * @brief 独立 FDCAN3 云台上部联调固件（Pitch DM4310 + 双摩擦轮 M3508 + DT7 + seria）
 * @note
 * - 仅初始化 FDCAN3 / UART5 / UART7，绝不驱动底盘（FDCAN1）和 Yaw（FDCAN2）。
 * - 默认上电安全失能（Pitch 0xFD / 摩擦轮 0 A）；内置已定版 Pitch（硬件 0xFE 零点、串级 PID + 重力/TF10 弹簧连杆）与双摩擦轮 1 阶 LADRC 参数。
 * - 支持 DT7 与 seria 双模式：DT7 在线时 SW2 下位强制全停、SW2 中/上位启用 Pitch（右摇杆 ch1）、SW1 中/上位启动双摩擦轮；DT7 离线时可纯 seria 独立调测。
 */

#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "task.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "alg_conversion.h"
#include "alg_gravity_comp.h"
#include "alg_motion.h"
#include "alg_pid.h"
#include "app_seria_link.h"
#include "board_config.h"
#include "bsp_fdcan.h"
#include "bsp_uart.h"
#include "dev_dji_dt7.h"
#include "dev_dji_motor.h"
#include "dev_dm_motor.h"
#include "dev_peripheral.h"

#define PITCH_TX_ID 0x02U
#define PITCH_RX_ID 0x12U
#define FRIC_TX_ID 0x200U
#define FRIC_LEFT_RX_ID 0x202U
#define FRIC_RIGHT_RX_ID 0x201U

static const int8_t kPitchDir = -1;
static const float kPitchZeroAngle = 0.0f; // 水平处已通过 0xFE 写入硬件零点
static const float kPitchMinRad = -0.27f;
static const float kPitchMaxRad = 1.13f;
static const float kPitchTripMarginRad = 0.12f;
static const float kPitchRampRateRadS = 0.80f;
static const float kPitchMaxSafeOmega = 8.0f;
static const float kPitchMaxSafeTempC = 75.0f;
static const float kPitchCoulombFfNm = 0.10f;
static const float kPitchCoulombSmoothW = 0.10f;

static const int8_t kFricLeftDir = 1;
static const int8_t kFricRightDir = -1;
static const float kFricMaxSafeOmegaRadS = 950.0f;
static const float kFricMaxSafeTempC = 75.0f;
static const float kFricMismatchThreshRadS = 250.0f;
static const float kFricReadyTolRadS = 30.0f;
static const float kFricStopCutoffRadS = 2.0f;
static const float kFricRampRiseRateRadS2 = 600.0f;
static const float kFricLowTestOmegaRadS = 150.0f;

static const int16_t kRcDeadband = 15;
static const float kRcFullScale = 660.0f;
static const int16_t kRcWheelThreshold = 300;
static const float kRadToDeg = 57.2957795130823208768f;

enum
{
  kControlPeriodMs = 1U,
  kTelemetryPeriodMs = 20U, // 50 Hz @ 115200 bps (78 B * 50 = 3.9 KB/s)
  kFricMismatchTripMs = 500U,
};

typedef enum
{
  kFricModeOff = 0,
  kFricModeDual = 1,
} UpperFricRunMode;

typedef enum
{
  kUpperStatusPitchOk = (1U << 0),
  kUpperStatusFricLOk = (1U << 1),
  kUpperStatusFricROk = (1U << 2),
  kUpperStatusRcOk = (1U << 3),
  kUpperStatusPitchEn = (1U << 4),
  kUpperStatusFricEn = (1U << 5),
  kUpperStatusFricRdy = (1U << 6),
  kUpperStatusRcAct = (1U << 7),
  kUpperStatusEstop = (1U << 8),
  kUpperStatusPitchTrip = (1U << 9),
  kUpperStatusFricTrip = (1U << 10),
  kUpperStatusDmFault = (1U << 11),
  kUpperStatusTorqSat = (1U << 12),
  kUpperStatusCurSat = (1U << 13),
  kUpperStatusFricAvail = (1U << 14),
} BringupUpperStatusBit;

typedef enum
{
  kUpperParamPitchTargetRad = 0x01U,
  kUpperParamPitchPosKp = 0x02U,
  kUpperParamPitchVelKp = 0x03U,
  kUpperParamPitchVelKi = 0x04U,
  kUpperParamPitchKgGrav = 0x05U,
  kUpperParamPitchTorqueMax = 0x06U,
  kUpperParamFricTargetOmega = 0x07U,
  kUpperParamFricB0 = 0x08U,
  kUpperParamFricCurMax = 0x09U,
  kUpperParamRcPitchRate = 0x0AU,
} BringupUpperParamId;

typedef enum
{
  kUpperActionEstop = 0x01U,
  kUpperActionClearFault = 0x02U,
  kUpperActionStopAll = 0x03U,
  kUpperActionPitchEnableHold = 0x04U,
  kUpperActionPitchEnableZero = 0x05U,
  kUpperActionPitchDisable = 0x06U,
  kUpperActionFricDualLow = 0x07U,
  kUpperActionFricDualTarget = 0x08U,
  kUpperActionFricSoftStop = 0x09U,
  kUpperActionSavePitchHwZero = 0x0AU,
} BringupUpperActionId;

#pragma pack(push, 1)

// 78 B 上行帧：2B head + 74B payload (CH0..CH18) + 2B CRC16-Modbus LE
typedef struct
{
  uint8_t head[2];      // {0xAA, 0x55}
  uint32_t t_ms;        // CH0: 毫秒时间戳 (ms)
  uint16_t status_bits; // CH1: BringupUpperStatusBit
  float pitch_target;   // CH2: Pitch 斜坡参考角 (rad)
  float pitch_rad;      // CH3: Pitch 反馈角 (rad)
  float pitch_deg;      // CH4: Pitch 反馈角 (deg)
  float pitch_omega;    // CH5: Pitch 角速度 (rad/s)
  float pitch_tau_cmd;  // CH6: Pitch 下发力矩 (Nm)
  float pitch_tau_fb;   // CH7: Pitch 反馈力矩 (Nm)
  float pitch_grav_ff;  // CH8: Pitch 重力+弹簧前馈 (Nm)
  float pitch_dm_err;   // CH9: DM4310 原始 error_code (0..15)
  float fric_target;    // CH10: 摩擦轮斜坡目标角速度 (rad/s)
  float fric_l_omega;   // CH11: 左摩擦轮反馈角速度 (rad/s)
  float fric_r_omega;   // CH12: 右摩擦轮反馈角速度 (rad/s)
  float fric_cur_l;     // CH13: 左摩擦轮下发电流 (A)
  float fric_cur_r;     // CH14: 右摩擦轮下发电流 (A)
  float temp_pitch;     // CH15: Pitch 最高温度 (degC)
  float temp_fric_max;  // CH16: 摩擦轮最高温度 (degC)
  uint32_t can_rx_cnt;  // CH17: FDCAN3 累计接收帧数
  uint32_t rc_rx_cnt;   // CH18: DT7 累计有效帧数
  uint16_t crc16;       // CRC16-Modbus LE
} BringupUpperTelemetryFrame;

#pragma pack(pop)

_Static_assert(sizeof(BringupUpperTelemetryFrame) == 78U,
               "BringupUpperTelemetryFrame must be 78 bytes");

static DmMotor s_pitch;
static DmMotorServiceTracker s_pitch_tracker;
static DmMotorServiceConfig s_pitch_svc_cfg;
static PidObject s_pitch_pos_pid;
static PidObject s_pitch_vel_pid;
static MotionRamp s_pitch_ramp;
static GravityCompConfig s_pitch_grav_cfg;

static DjiMotor s_fric_left;
static DjiMotor s_fric_right;
static MotionRamp s_fric_ramp;
static float s_fric_prev_ramp_omega = 0.0f;

static SeriaLink s_link;
static volatile uint32_t s_can_rx_count = 0U;

static bool s_estop = false;
static bool s_pitch_enable_req = false;
static bool s_pitch_tripped = false;
static bool s_pitch_was_closed_loop = false;
static bool s_clear_err_req = false;
static bool s_save_hw_zero_req = false;
static float s_pitch_target_rad = 0.0f;
static float s_pitch_torque_max = 5.0f;

static UpperFricRunMode s_fric_mode = kFricModeOff;
static bool s_fric_tripped = false;
static bool s_fric_rc_armed = false;
static uint32_t s_fric_mismatch_ms = 0U;
static float s_fric_target_omega = 650.0f;
static float s_fric_omega_0 = 80.0f;
static float s_fric_omega_c = 20.0f;
static float s_fric_b0 = 530.0f;
static float s_fric_cur_max = 8.0f;

static float s_rc_pitch_rate = 1.2f;
static bool s_prev_dt7_online = false;
static bool s_prev_wheel_clear = false;

static bool s_has_telemetry_tx = false;
static uint32_t s_last_telemetry_ms = 0U;

static const osThreadAttr_t s_task_attr = {
    .name = "BringupUpper",
    .stack_size = 1024 * 4,
    .priority = (osPriority_t)osPriorityNormal,
};

static float SanitizeFloat(float v)
{
  return isfinite(v) ? v : 0.0f;
}

static bool InRange(float v, float lo, float hi)
{
  return isfinite(v) && v >= lo && v <= hi;
}

static float NormalizeStick(int16_t raw, int16_t deadband, float full_scale)
{
  if (full_scale <= (float)deadband)
  {
    return 0.0f;
  }
  int32_t abs_raw = (raw < 0) ? -(int32_t)raw : (int32_t)raw;
  if (abs_raw <= (int32_t)deadband)
  {
    return 0.0f;
  }
  float mag =
      ((float)abs_raw - (float)deadband) / (full_scale - (float)deadband);
  float sign = (raw < 0) ? -1.0f : 1.0f;
  return MathClamp(sign * mag, -1.0f, 1.0f);
}

static void UpperCanRxCallback(uint32_t std_id, uint8_t *rx_buffer)
{
  if (rx_buffer == NULL)
  {
    return;
  }
  if (std_id == PITCH_RX_ID)
  {
    DmMotorUpdate(&s_pitch, rx_buffer);
    s_can_rx_count++;
  }
  else if (std_id == FRIC_LEFT_RX_ID)
  {
    DjiMotorUpdate(&s_fric_left, rx_buffer);
    s_can_rx_count++;
  }
  else if (std_id == FRIC_RIGHT_RX_ID)
  {
    DjiMotorUpdate(&s_fric_right, rx_buffer);
    s_can_rx_count++;
  }
}

static void UpperUartRxCallback(uint8_t *rx_buffer, uint16_t rx_length)
{
  SeriaLinkFeedBytes(&s_link, rx_buffer, rx_length);
}

static void ResetPitchLoop(void)
{
  PidReset(&s_pitch_pos_pid);
  PidReset(&s_pitch_vel_pid);
  s_pitch_was_closed_loop = false;
}

static void ForceStopFriction(void)
{
  s_fric_mode = kFricModeOff;
  s_fric_mismatch_ms = 0U;
  DjiMotorDisable(&s_fric_left);
  DjiMotorDisable(&s_fric_right);
  DjiMotorSetLadrcFeedforward(&s_fric_left, 0.0f, 0.0f, 0.0f);
  DjiMotorSetLadrcFeedforward(&s_fric_right, 0.0f, 0.0f, 0.0f);
}

static bool StepSingleWheel(DjiMotor *motor, const DjiMotorSnapshot *snap,
                            float target_omega, float ref_accel,
                            float current_max, float *cmd_out)
{
  if (snap->guard_state != kPeripheralStateEnabled)
  {
    (void)DjiMotorEnable(motor);
  }
  DjiMotorSetLadrcFeedforward(motor, 0.0f, fmaxf(0.0f, ref_accel), 0.0f);
  motor->state.given_omega = target_omega;
  DjiMotorCurrentCalculateWithFeedback(motor, snap->continuous_angle,
                                       snap->omega);
  float raw_i = motor->state.given_current;
  // 拼装发射机构电气隔离保护：严格禁止负电流主动刹车，仅允许正向驱动
  float clamped_i = MathClamp(raw_i, 0.0f, current_max);
  motor->state.given_current = clamped_i;
  DjiMotorTrackOutput(motor, clamped_i);
  if (cmd_out != NULL)
  {
    *cmd_out = clamped_i;
  }
  return (raw_i > current_max + 1e-4f);
}

static void ProcessCommands(bool pitch_online, float pitch_rel,
                            bool pitch_closed_loop_req, bool fric_avail,
                            float coast_omega)
{
  SeriaRxCommand cmd;
  while (SeriaLinkPollCommand(&s_link, &cmd))
  {
    if (cmd.cmd == (uint8_t)kSeriaCmdSetParam)
    {
      switch ((BringupUpperParamId)cmd.param_id)
      {
      case kUpperParamPitchTargetRad:
        if (InRange(cmd.value, kPitchMinRad, kPitchMaxRad))
        {
          s_pitch_target_rad = cmd.value;
        }
        break;
      case kUpperParamPitchPosKp:
        if (InRange(cmd.value, 0.0f, 30.0f))
        {
          (void)PidSetGains(&s_pitch_pos_pid, cmd.value, s_pitch_pos_pid.ki,
                            s_pitch_pos_pid.kd);
        }
        break;
      case kUpperParamPitchVelKp:
        if (InRange(cmd.value, 0.0f, 3.0f))
        {
          (void)PidSetGains(&s_pitch_vel_pid, cmd.value, s_pitch_vel_pid.ki,
                            s_pitch_vel_pid.kd);
        }
        break;
      case kUpperParamPitchVelKi:
        if (InRange(cmd.value, 0.0f, 12.0f))
        {
          (void)PidSetGains(&s_pitch_vel_pid, s_pitch_vel_pid.kp, cmd.value,
                            s_pitch_vel_pid.kd);
        }
        break;
      case kUpperParamPitchKgGrav:
        if (InRange(cmd.value, 0.0f, 3.5f))
        {
          s_pitch_grav_cfg.kg_gravity = cmd.value;
        }
        break;
      case kUpperParamPitchTorqueMax:
        if (InRange(cmd.value, 0.5f, 6.0f))
        {
          s_pitch_torque_max = cmd.value;
          s_pitch_vel_pid.output_max = cmd.value;
          s_pitch_vel_pid.integral_max = fminf(cmd.value, 3.0f);
        }
        break;
      case kUpperParamFricTargetOmega:
        if (InRange(cmd.value, 0.0f, 800.0f))
        {
          s_fric_target_omega = cmd.value;
        }
        break;
      case kUpperParamFricB0:
        if (InRange(cmd.value, 50.0f, 1000.0f))
        {
          s_fric_b0 = cmd.value;
          (void)DjiMotorSetLadrcB0(&s_fric_left, s_fric_b0);
          (void)DjiMotorSetLadrcB0(&s_fric_right, s_fric_b0);
        }
        break;
      case kUpperParamFricCurMax:
        if (InRange(cmd.value, 1.0f, 12.0f))
        {
          s_fric_cur_max = cmd.value;
        }
        break;
      case kUpperParamRcPitchRate:
        if (InRange(cmd.value, 0.2f, 3.0f))
        {
          s_rc_pitch_rate = cmd.value;
        }
        break;
      default:
        break;
      }
      continue;
    }

    if (cmd.cmd == (uint8_t)kSeriaCmdAction)
    {
      switch ((BringupUpperActionId)cmd.param_id)
      {
      case kUpperActionEstop:
        s_estop = true;
        s_pitch_enable_req = false;
        ResetPitchLoop();
        ForceStopFriction();
        break;
      case kUpperActionClearFault:
        s_estop = false;
        s_pitch_tripped = false;
        s_fric_tripped = false;
        s_clear_err_req = true;
        ForceStopFriction();
        break;
      case kUpperActionStopAll:
        s_pitch_enable_req = false;
        ResetPitchLoop();
        ForceStopFriction();
        break;
      case kUpperActionPitchEnableHold:
        if (!s_estop && !s_pitch_tripped && pitch_online && isfinite(pitch_rel))
        {
          s_pitch_target_rad =
              MathClamp(pitch_rel, kPitchMinRad, kPitchMaxRad);
          s_pitch_enable_req = true;
        }
        break;
      case kUpperActionPitchEnableZero:
        if (!s_estop && !s_pitch_tripped && pitch_online)
        {
          s_pitch_target_rad = 0.0f;
          s_pitch_enable_req = true;
        }
        break;
      case kUpperActionPitchDisable:
        s_pitch_enable_req = false;
        ResetPitchLoop();
        break;
      case kUpperActionFricDualLow:
        if (!s_estop && !s_fric_tripped && fric_avail)
        {
          s_fric_target_omega = kFricLowTestOmegaRadS;
          s_fric_mismatch_ms = 0U;
          if (s_fric_mode != kFricModeDual)
          {
            s_fric_ramp.value = coast_omega;
            s_fric_prev_ramp_omega = coast_omega;
          }
          s_fric_mode = kFricModeDual;
        }
        break;
      case kUpperActionFricDualTarget:
        if (!s_estop && !s_fric_tripped && fric_avail)
        {
          s_fric_mismatch_ms = 0U;
          if (s_fric_mode != kFricModeDual)
          {
            s_fric_ramp.value = coast_omega;
            s_fric_prev_ramp_omega = coast_omega;
          }
          s_fric_mode = kFricModeDual;
        }
        break;
      case kUpperActionFricSoftStop:
        ForceStopFriction();
        break;
      case kUpperActionSavePitchHwZero:
        if (!pitch_closed_loop_req && !s_pitch_was_closed_loop && pitch_online)
        {
          s_save_hw_zero_req = true;
          s_pitch_tripped = false;
          s_pitch_target_rad = 0.0f;
        }
        break;
      default:
        break;
      }
    }
  }
}

static void BringupUpperTask(void *argument)
{
  (void)argument;
  const float kDt = (float)kControlPeriodMs * 0.001f;

  PeripheralManagerInit();

  (void)SeriaLinkInit(&s_link, &huart7, kSeriaDefaultBaudrate,
                      UpperUartRxCallback);

  Dt7Init();
  UartInit(&huart5, Dt7RxCallback);
  (void)PeripheralManagerRegister(&g_dt7_object.guard, false);

  // 初始化 Pitch DM4310（已定版串级 PID + 重力/TF10 弹簧连杆参数）
  PidConfig pos_cfg = {
      .kp = 21.5f,
      .ki = 0.0f,
      .kd = 0.0f,
      .sampling_time = kDt,
      .inv_dt = 1.0f / kDt,
      .is_derivativeonfeedback_enabled = true,
      .is_antiwindup_enabled = true,
      .output_max = 12.0f,
      .integral_max = 1.0f,
  };
  PidConfig vel_cfg = {
      .kp = 1.25f,
      .ki = 2.0f,
      .kd = 0.0f,
      .sampling_time = kDt,
      .inv_dt = 1.0f / kDt,
      .is_derivativeonfeedback_enabled = true,
      .is_antiwindup_enabled = true,
      .output_max = s_pitch_torque_max,
      .integral_max = 3.0f,
  };
  PidInit(&s_pitch_pos_pid, &pos_cfg);
  PidInit(&s_pitch_vel_pid, &vel_cfg);
  s_pitch_ramp.value = 0.0f;

  GravityCompConfigInit(&s_pitch_grav_cfg);
  s_pitch_grav_cfg.kg_gravity = 2.9588f;
  s_pitch_grav_cfg.com_phase_rad = 0.11868f;
  s_pitch_grav_cfg.spring_mode = kSpringCompLinkage;
  s_pitch_grav_cfg.linkage_r1 = 0.058630f;
  s_pitch_grav_cfg.linkage_r2 = 0.023171f;
  s_pitch_grav_cfg.linkage_angle_offset = -1.243871f;
  s_pitch_grav_cfg.linkage_rest_length = 0.0300f;
  s_pitch_grav_cfg.linkage_stiffness = 1960.0f;
  s_pitch_grav_cfg.linkage_preload = 0.0f;
  s_pitch_grav_cfg.linkage_torque_sign = 1.0f;
  s_pitch_grav_cfg.linkage_tension_only = true;
  s_pitch_grav_cfg.output_limit = s_pitch_torque_max;

  DmMotorServiceConfigInit(&s_pitch_svc_cfg);
  DmMotorServiceReset(&s_pitch_tracker);
  DmMotorInit(&s_pitch, kDmMotorTypeJ4310, kDmMotorModeMit, PITCH_TX_ID,
              PITCH_RX_ID);
  DmMotorSetDirection(&s_pitch, kPitchDir);
  (void)PeripheralManagerRegister(&s_pitch.guard, false);

  // 初始化双摩擦轮 M3508 直驱（已定版 1 阶 LADRC 参数）
  DjiMotorLadrcConfig ladrc_cfg = {
      .omega_0 = s_fric_omega_0,
      .omega_c = s_fric_omega_c,
      .b0 = s_fric_b0,
      .period_ms = kControlPeriodMs,
  };
  (void)DjiMotorInitLadrc(&s_fric_left, kDjiMotorM3508, kDjiMotorModeSpeed,
                          &ladrc_cfg);
  s_fric_left.state.id = FRIC_LEFT_RX_ID;
  DjiMotorSetDirection(&s_fric_left, kFricLeftDir);
  (void)PeripheralManagerRegister(&s_fric_left.guard, false);

  (void)DjiMotorInitLadrc(&s_fric_right, kDjiMotorM3508, kDjiMotorModeSpeed,
                          &ladrc_cfg);
  s_fric_right.state.id = FRIC_RIGHT_RX_ID;
  DjiMotorSetDirection(&s_fric_right, kFricRightDir);
  (void)PeripheralManagerRegister(&s_fric_right.guard, false);
  s_fric_ramp.value = 0.0f;

  // 仅初始化 FDCAN3
  FdcanInit(&hfdcan3, UpperCanRxCallback);

  for (;;)
  {
    uint32_t now_ms = HAL_GetTick();
    PeripheralManagerUpdateAll(now_ms);

    uint32_t can_rx_now = s_can_rx_count;
    DmMotorSnapshot pitch_snap = {0};
    DjiMotorSnapshot fric_l_snap = {0};
    DjiMotorSnapshot fric_r_snap = {0};
    (void)DmMotorGetSnapshot(&s_pitch, &pitch_snap);
    (void)DjiMotorGetSnapshot(&s_fric_left, &fric_l_snap);
    (void)DjiMotorGetSnapshot(&s_fric_right, &fric_r_snap);

    bool pitch_online = PeripheralIsOnline(&s_pitch.guard) &&
                        pitch_snap.angle_initialized && (can_rx_now > 0U);
    float pitch_rel = pitch_online ? (pitch_snap.angle - kPitchZeroAngle) : 0.0f;
    float pitch_temp =
        pitch_online
            ? fmaxf(pitch_snap.temperature_mos, pitch_snap.temperature_rotor)
            : 0.0f;
    bool dm_fault = (pitch_snap.guard_state == kPeripheralStateFault) ||
                    (pitch_online && DmMotorErrorIsFault(pitch_snap.error_code));

    bool fric_l_online = PeripheralIsOnline(&s_fric_left.guard);
    bool fric_r_online = PeripheralIsOnline(&s_fric_right.guard);
    bool fric_avail = fric_l_online && fric_r_online;
    float fric_l_omega = fric_l_online ? SanitizeFloat(fric_l_snap.omega) : 0.0f;
    float fric_r_omega = fric_r_online ? SanitizeFloat(fric_r_snap.omega) : 0.0f;
    float coast_omega =
        fric_avail ? fmaxf(0.0f, fminf(fric_l_omega, fric_r_omega)) : 0.0f;
    float temp_fric_max =
        fmaxf(fric_l_online ? SanitizeFloat(fric_l_snap.temperature) : 0.0f,
              fric_r_online ? SanitizeFloat(fric_r_snap.temperature) : 0.0f);

    // 任一摩擦轮离线/被电气隔离时仅标记摩擦轮不可用，不触发 Pitch 急停或故障锁存
    if (!fric_avail)
    {
      ForceStopFriction();
      s_fric_rc_armed = false;
    }

    Dt7Snapshot rc = {0};
    bool has_rc = Dt7GetSnapshot(&rc);
    bool dt7_online = has_rc &&
                      ((rc.guard_state == kPeripheralStateDisabled) ||
                       (rc.guard_state == kPeripheralStateEnabled));

    // DT7 断连立即安全退出
    if (s_prev_dt7_online && !dt7_online)
    {
      s_pitch_enable_req = false;
      s_fric_rc_armed = false;
      ResetPitchLoop();
      ForceStopFriction();
    }

    // DT7 双下位拨轮向下边沿清错
    bool wheel_clear_active = dt7_online && SwitchIsDown(rc.rocker.sw2) &&
                              SwitchIsDown(rc.rocker.sw1) &&
                              (rc.rocker.wheel < -kRcWheelThreshold);
    if (wheel_clear_active && !s_prev_wheel_clear)
    {
      s_estop = false;
      s_pitch_tripped = false;
      s_fric_tripped = false;
      s_pitch_enable_req = false;
      s_fric_rc_armed = false;
      ResetPitchLoop();
      ForceStopFriction();
      s_clear_err_req = true;
    }
    s_prev_wheel_clear = wheel_clear_active;

    bool rc_pitch_active = false;
    bool rc_fric_active = false;
    if (dt7_online)
    {
      if (SwitchIsDown(rc.rocker.sw2))
      {
        s_pitch_enable_req = false;
        s_fric_rc_armed = false;
        ResetPitchLoop();
        ForceStopFriction();
      }
      else
      {
        rc_pitch_active = !s_estop && !s_pitch_tripped;
        if (SwitchIsDown(rc.rocker.sw1))
        {
          ForceStopFriction();
          if (fric_avail)
          {
            s_fric_rc_armed = true;
          }
        }
        else if (fric_avail && s_fric_rc_armed && !s_estop && !s_fric_tripped)
        {
          rc_fric_active = true;
          if (s_fric_mode != kFricModeDual)
          {
            s_fric_mismatch_ms = 0U;
            s_fric_ramp.value = coast_omega;
            s_fric_prev_ramp_omega = coast_omega;
            s_fric_mode = kFricModeDual;
          }
        }
      }
    }
    s_prev_dt7_online = dt7_online;

    bool pitch_req = rc_pitch_active || s_pitch_enable_req;
    ProcessCommands(pitch_online, pitch_rel, pitch_req, fric_avail,
                    coast_omega);
    pitch_req = (rc_pitch_active && !s_estop && !s_pitch_tripped) ||
                s_pitch_enable_req;

    // 1. Pitch 安全护栏
    if (pitch_req)
    {
      if (!pitch_online || dm_fault || !isfinite(pitch_rel) ||
          !isfinite(pitch_snap.omega) || pitch_temp >= kPitchMaxSafeTempC ||
          pitch_rel < (kPitchMinRad - kPitchTripMarginRad) ||
          pitch_rel > (kPitchMaxRad + kPitchTripMarginRad) ||
          fabsf(pitch_snap.omega) > kPitchMaxSafeOmega || s_estop)
      {
        if (!s_estop)
        {
          s_pitch_tripped = true;
        }
        s_pitch_enable_req = false;
        rc_pitch_active = false;
        pitch_req = false;
        ResetPitchLoop();
      }
    }

    bool pitch_active =
        pitch_req && !s_estop && !s_pitch_tripped && pitch_online && !dm_fault;
    float pitch_tau_cmd = 0.0f;
    float pitch_grav_ff = 0.0f;
    bool pitch_torq_sat = false;

    if (pitch_active && pitch_snap.guard_state == kPeripheralStateEnabled)
    {
      if (!s_pitch_was_closed_loop)
      {
        s_pitch_target_rad = MathClamp(pitch_rel, kPitchMinRad, kPitchMaxRad);
        s_pitch_ramp.value = s_pitch_target_rad;
        PidReset(&s_pitch_pos_pid);
        PidReset(&s_pitch_vel_pid);
        s_pitch_was_closed_loop = true;
      }

      if (rc_pitch_active)
      {
        float npitch = NormalizeStick(rc.rocker.ch1, kRcDeadband, kRcFullScale);
        if (npitch != 0.0f)
        {
          s_pitch_target_rad = MathClamp(
              s_pitch_target_rad + npitch * s_rc_pitch_rate * kDt,
              kPitchMinRad, kPitchMaxRad);
        }
      }

      float clamped_target =
          MathClamp(s_pitch_target_rad, kPitchMinRad, kPitchMaxRad);
      float ramp_rate = rc_pitch_active
                            ? fmaxf(kPitchRampRateRadS, s_rc_pitch_rate)
                            : kPitchRampRateRadS;
      float pos_ref = MotionRampUpdate(&s_pitch_ramp, clamped_target, ramp_rate,
                                       ramp_rate, kDt);

      float vel_target = PidCalculate(&s_pitch_pos_pid, pos_ref, pitch_rel);
      float vel_out = PidCalculate(&s_pitch_vel_pid, vel_target, pitch_snap.omega);
      float coulomb_ff =
          kPitchCoulombFfNm * tanhf(vel_target / kPitchCoulombSmoothW);

      s_pitch_grav_cfg.output_limit = s_pitch_torque_max;
      GravityCompOutput comp =
          GravityCompCalculate(&s_pitch_grav_cfg, pitch_rel);
      pitch_grav_ff = comp.total_torque;

      float raw_tau = vel_out + coulomb_ff + pitch_grav_ff;
      pitch_tau_cmd =
          MathClamp(raw_tau, -s_pitch_torque_max, s_pitch_torque_max);
      pitch_torq_sat =
          s_pitch_vel_pid.is_saturated || (pitch_tau_cmd != raw_tau);
      if (pitch_tau_cmd != raw_tau && s_pitch_vel_pid.is_antiwindup_enabled &&
          s_pitch_vel_pid.inv_dt > 0.0f)
      {
        PidTrackOutput(&s_pitch_vel_pid, pitch_tau_cmd - raw_tau,
                       s_pitch_vel_pid.inv_dt);
      }
    }
    else
    {
      ResetPitchLoop();
    }

    uint32_t pitch_tx_id = 0U;
    uint8_t pitch_tx_data[8] = {0};
    bool pitch_should_tx = false;
    bool clear_req = s_clear_err_req;
    s_clear_err_req = false;
    bool save_zero_req = s_save_hw_zero_req;
    s_save_hw_zero_req = false;

    if (save_zero_req && !pitch_active && !s_pitch_was_closed_loop &&
        pitch_snap.guard_state == kPeripheralStateDisabled)
    {
      DmMotorPackZeroOffset(&s_pitch, pitch_tx_data);
      (void)FdcanTransmit(&hfdcan3, pitch_tx_data, 8U, DmMotorTxId(&s_pitch));
    }
    else
    {
      (void)DmMotorServiceStep(&s_pitch, &s_pitch_tracker, &s_pitch_svc_cfg,
                               pitch_active, clear_req, 0.0f, 0.0f, 0.0f, 0.0f,
                               pitch_tau_cmd, now_ms, &pitch_tx_id,
                               pitch_tx_data, &pitch_should_tx);
      if (pitch_should_tx)
      {
        (void)FdcanTransmit(&hfdcan3, pitch_tx_data, 8U, pitch_tx_id);
      }
    }

    // 2. 双摩擦轮安全护栏与单向驱动（禁止负电流主动刹车）1 阶 LADRC 控制
    if (s_fric_mode != kFricModeOff)
    {
      bool over_temp = (temp_fric_max >= kFricMaxSafeTempC);
      bool over_speed = (fabsf(fric_l_omega) > kFricMaxSafeOmegaRadS) ||
                        (fabsf(fric_r_omega) > kFricMaxSafeOmegaRadS);
      bool mismatch_trip = false;
      if (s_fric_target_omega > kFricStopCutoffRadS)
      {
        if (fabsf(fric_l_omega - fric_r_omega) > kFricMismatchThreshRadS)
        {
          s_fric_mismatch_ms += kControlPeriodMs;
          if (s_fric_mismatch_ms >= kFricMismatchTripMs)
          {
            mismatch_trip = true;
          }
        }
        else
        {
          s_fric_mismatch_ms = 0U;
        }
      }
      else
      {
        s_fric_mismatch_ms = 0U;
      }

      if (over_temp || over_speed || mismatch_trip || s_estop)
      {
        if (!s_estop)
        {
          s_fric_tripped = true;
        }
        ForceStopFriction();
      }
    }
    else
    {
      s_fric_mismatch_ms = 0U;
    }

    float fric_ref_omega = 0.0f;
    float fric_cur_l = 0.0f;
    float fric_cur_r = 0.0f;
    bool fric_cur_sat = false;
    bool fric_ready = false;

    if (s_fric_mode != kFricModeOff && fric_avail && !s_estop &&
        !s_fric_tripped)
    {
      if (s_fric_target_omega <= kFricStopCutoffRadS)
      {
        ForceStopFriction();
        s_fric_ramp.value = coast_omega;
        s_fric_prev_ramp_omega = coast_omega;
      }
      else
      {
        if (s_fric_target_omega < s_fric_ramp.value)
        {
          // 目标降低时不施加负加速度前馈或主动减速斜坡，由 0 A 自然滑行回落
          s_fric_ramp.value = s_fric_target_omega;
          s_fric_prev_ramp_omega = s_fric_target_omega;
          fric_ref_omega = s_fric_target_omega;
        }
        else
        {
          fric_ref_omega = MotionRampUpdate(&s_fric_ramp, s_fric_target_omega,
                                            kFricRampRiseRateRadS2,
                                            kFricRampRiseRateRadS2, kDt);
        }
        float ref_accel =
            fmaxf(0.0f, (fric_ref_omega - s_fric_prev_ramp_omega) / kDt);
        s_fric_prev_ramp_omega = fric_ref_omega;

        bool sat_l = StepSingleWheel(&s_fric_left, &fric_l_snap, fric_ref_omega,
                                     ref_accel, s_fric_cur_max, &fric_cur_l);
        bool sat_r = StepSingleWheel(&s_fric_right, &fric_r_snap,
                                     fric_ref_omega, ref_accel, s_fric_cur_max,
                                     &fric_cur_r);
        fric_cur_sat = sat_l || sat_r;
        fric_ready = (s_fric_target_omega > 10.0f) &&
                     (fabsf(fric_l_omega - s_fric_target_omega) <=
                      kFricReadyTolRadS) &&
                     (fabsf(fric_r_omega - s_fric_target_omega) <=
                      kFricReadyTolRadS);
      }
    }
    else
    {
      DjiMotorDisable(&s_fric_left);
      DjiMotorDisable(&s_fric_right);
      s_fric_ramp.value = coast_omega;
      s_fric_prev_ramp_omega = coast_omega;
    }

    DjiMotor *fric_group[2] = {&s_fric_left, &s_fric_right};
    uint8_t fric_tx_data[8] = {0};
    DjiMotorPackCurrentGroup(fric_group, 2U, FRIC_TX_ID, fric_tx_data);
    (void)FdcanTransmit(&hfdcan3, fric_tx_data, 8U, FRIC_TX_ID);

    // 3. 上行遥测（50 Hz / 78 B）
    if (!s_has_telemetry_tx ||
        (uint32_t)(now_ms - s_last_telemetry_ms) >= kTelemetryPeriodMs)
    {
      s_last_telemetry_ms = now_ms;
      s_has_telemetry_tx = true;

      uint16_t status = 0U;
      if (pitch_online)
      {
        status |= (uint16_t)kUpperStatusPitchOk;
      }
      if (fric_l_online)
      {
        status |= (uint16_t)kUpperStatusFricLOk;
      }
      if (fric_r_online)
      {
        status |= (uint16_t)kUpperStatusFricROk;
      }
      if (dt7_online)
      {
        status |= (uint16_t)kUpperStatusRcOk;
      }
      if (s_pitch_was_closed_loop)
      {
        status |= (uint16_t)kUpperStatusPitchEn;
      }
      if (s_fric_mode != kFricModeOff)
      {
        status |= (uint16_t)kUpperStatusFricEn;
      }
      if (fric_ready)
      {
        status |= (uint16_t)kUpperStatusFricRdy;
      }
      if ((rc_pitch_active && s_pitch_was_closed_loop) ||
          (rc_fric_active && s_fric_mode != kFricModeOff))
      {
        status |= (uint16_t)kUpperStatusRcAct;
      }
      if (s_estop)
      {
        status |= (uint16_t)kUpperStatusEstop;
      }
      if (s_pitch_tripped)
      {
        status |= (uint16_t)kUpperStatusPitchTrip;
      }
      if (s_fric_tripped)
      {
        status |= (uint16_t)kUpperStatusFricTrip;
      }
      if (dm_fault)
      {
        status |= (uint16_t)kUpperStatusDmFault;
      }
      if (pitch_torq_sat)
      {
        status |= (uint16_t)kUpperStatusTorqSat;
      }
      if (fric_cur_sat)
      {
        status |= (uint16_t)kUpperStatusCurSat;
      }
      if (fric_avail)
      {
        status |= (uint16_t)kUpperStatusFricAvail;
      }

      BringupUpperTelemetryFrame frame;
      memset(&frame, 0, sizeof(frame));
      frame.head[0] = (uint8_t)kSeriaFrameHead0;
      frame.head[1] = (uint8_t)kSeriaFrameHead1;
      frame.t_ms = now_ms;
      frame.status_bits = status;
      frame.pitch_target =
          SanitizeFloat(s_pitch_was_closed_loop ? s_pitch_ramp.value
                                                : s_pitch_target_rad);
      frame.pitch_rad = SanitizeFloat(pitch_rel);
      frame.pitch_deg = SanitizeFloat(pitch_rel * kRadToDeg);
      frame.pitch_omega = SanitizeFloat(pitch_online ? pitch_snap.omega : 0.0f);
      frame.pitch_tau_cmd = SanitizeFloat(pitch_tau_cmd);
      frame.pitch_tau_fb =
          SanitizeFloat(pitch_online ? pitch_snap.torque : 0.0f);
      frame.pitch_grav_ff = SanitizeFloat(pitch_grav_ff);
      frame.pitch_dm_err = pitch_online ? (float)pitch_snap.error_code : 0.0f;
      frame.fric_target = SanitizeFloat(fric_ref_omega);
      frame.fric_l_omega = fric_l_omega;
      frame.fric_r_omega = fric_r_omega;
      frame.fric_cur_l = SanitizeFloat(fric_cur_l);
      frame.fric_cur_r = SanitizeFloat(fric_cur_r);
      frame.temp_pitch = SanitizeFloat(pitch_temp);
      frame.temp_fric_max = SanitizeFloat(temp_fric_max);
      frame.can_rx_cnt = can_rx_now;
      frame.rc_rx_cnt = rc.frame_count;

      (void)SeriaLinkSendFrame(&s_link, (uint8_t *)&frame,
                               (uint16_t)sizeof(frame));
    }

    osDelay(kControlPeriodMs);
  }
}

void board_init(void)
{
  board_core_init();
  board_gpio_init();
  board_init_fdcan3();
  board_init_uart5();
  board_init_uart7();
}

void BoardRtosInit(void)
{
  (void)osThreadNew(BringupUpperTask, NULL, &s_task_attr);
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
  (void)xTask;
  (void)pcTaskName;
  taskDISABLE_INTERRUPTS();
  for (;;)
  {
  }
}

void vApplicationMallocFailedHook(void)
{
  taskDISABLE_INTERRUPTS();
  for (;;)
  {
  }
}
