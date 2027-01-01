/**
 * @file bringup_chassis_demo.c
 * @brief 底盘 4×M3508 + DT7 遥控器 + 拨弹盘 DM4310（均挂 FDCAN1）联调 Demo
 * @note
 * - FDCAN1：LF(0x201/+1)、LB(0x202/+1)、RB(0x203/-1)、RF(0x204/-1) 与拨弹盘 DM4310(0x03/0x13/+1)。
 * - UART5：DT7 遥控器（100 kbps 8E2）；UART7：seria 115200 bps 50 Hz 遥测与在线调参。
 * - 安全门控：DT7 失联或 SW2 下位强制全机失能零输出；SW2 中位为 DT7 直控；SW2 上位为带遥控死人开关的 seria 单轮/拨弹盘点动模式。
 */

#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "task.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "alg_conversion.h"
#include "alg_kinetics.h"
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

#define APP_M3508_GEAR_RATIO (3591.0f / 187.0f)
#define CHASSIS_WHEEL_RADIUS_M 0.076215f
#define CHASSIS_LX_M 0.200f
#define CHASSIS_LY_M 0.249f
#define CHASSIS_GROUP_TX_ID 0x200U
#define DIAL_TX_ID 0x03U
#define DIAL_RX_ID 0x13U

static const float kWheelJogRotorOmega = 60.0f;
static const float kMaxWheelRotorOmega = 800.0f;
static const float kMaxSafeTempC = 75.0f;
static const float kVxRiseRate = 4.0f;
static const float kVxFallRate = 8.0f;
static const float kVyRiseRate = 4.0f;
static const float kVyFallRate = 8.0f;
static const float kOmegaRiseRate = 8.0f;
static const float kOmegaFallRate = 16.0f;
static const float kDialFeedStepRad = (2.0f * (float)M_PI) / 7.0f;
static const float kDialUnjamStepRad = 0.4f;
static const float kDialShotDurationS = 0.05f;
static const int16_t kRcDeadband = 15;
static const float kRcFullScale = 660.0f;
static const int16_t kWheelThreshold = 300;
static const uint32_t kBurstHoldMs = 300U;

enum
{
  kWheelLf = 0,
  kWheelLb = 1,
  kWheelRb = 2,
  kWheelRf = 3,
  kWheelCount = 4,
  kControlPeriodMs = 1U,
  kTelemetryPeriodMs = 20U,
};

typedef enum
{
  kJogNone = 0,
  kJogLf = 1,
  kJogLb = 2,
  kJogRb = 3,
  kJogRf = 4,
} ChassisJogMode;

typedef enum
{
  kChassisStatusRcOk = (1U << 0),
  kChassisStatusLfOk = (1U << 1),
  kChassisStatusLbOk = (1U << 2),
  kChassisStatusRbOk = (1U << 3),
  kChassisStatusRfOk = (1U << 4),
  kChassisStatusDialOk = (1U << 5),
  kChassisStatusChassisEn = (1U << 6),
  kChassisStatusDialEn = (1U << 7),
  kChassisStatusEstop = (1U << 8),
  kChassisStatusTrip = (1U << 9),
  kChassisStatusModeRc = (1U << 10),
  kChassisStatusModeJog = (1U << 11),
  kChassisStatusDialErr = (1U << 12),
  kChassisStatusCurSat = (1U << 13),
} BringupChassisStatusBit;

typedef enum
{
  kParamMaxSpeed = 0x01U,
  kParamMaxOmega = 0x02U,
  kParamWheelOmega0 = 0x03U,
  kParamWheelOmegaC = 0x04U,
  kParamWheelB0 = 0x05U,
  kParamCurMax = 0x06U,
  kParamDialPosKp = 0x07U,
  kParamDialVelKp = 0x08U,
  kParamDialTorqueMax = 0x09U,
  kParamDialFreq = 0x0AU,
} BringupChassisParamId;

typedef enum
{
  kActionEstop = 0x01U,
  kActionClearFault = 0x02U,
  kActionStopAll = 0x03U,
  kActionJogLf = 0x04U,
  kActionJogLb = 0x05U,
  kActionJogRb = 0x06U,
  kActionJogRf = 0x07U,
  kActionDialHold = 0x08U,
  kActionDialStepFwd = 0x09U,
  kActionDialStepRev = 0x0AU,
} BringupChassisActionId;

#pragma pack(push, 1)

// 78 B 上行帧：2B head + 74B payload + 2B CRC16-Modbus LE（50 Hz @ 115200 bps）
typedef struct
{
  uint8_t head[2];      // {0xAA, 0x55}
  uint32_t t_ms;        // CH0: 系统毫秒时间戳 (ms)
  uint16_t status_bits; // CH1: BringupChassisStatusBit
  float rc_ch3;         // CH2: 左摇杆前后 (ch3)
  float rc_ch2;         // CH3: 左摇杆左右 (ch2)
  float rc_ch0;         // CH4: 右摇杆左右 (ch0)
  float rc_sw;          // CH5: 开关编码 sw2 * 10 + sw1
  float rc_wheel;       // CH6: 左上拨轮
  float w_lf_omega;     // CH7: LF 轮速 (rad/s)
  float w_lb_omega;     // CH8: LB 轮速 (rad/s)
  float w_rb_omega;     // CH9: RB 轮速 (rad/s)
  float w_rf_omega;     // CH10: RF 轮速 (rad/s)
  float w_cur_sum;      // CH11: 四轮下发电流绝对值之和 (A)
  float dial_ref;       // CH12: 拨弹盘目标角 (rad)
  float dial_angle;     // CH13: 拨弹盘反馈角 (rad)
  float dial_omega;     // CH14: 拨弹盘反馈角速度 (rad/s)
  float dial_torque;    // CH15: 拨弹盘下发力矩 (Nm)
  float max_temp;       // CH16: 五台电机最高温度 (degC)
  uint32_t can_rx_cnt;  // CH17: FDCAN1 累计接收帧数
  uint32_t rc_rx_cnt;   // CH18: DT7 累计有效帧数
  uint16_t crc16;       // CRC16-Modbus LE
} BringupChassisTelemetryFrame;

#pragma pack(pop)

_Static_assert(sizeof(BringupChassisTelemetryFrame) == 78U,
               "BringupChassisTelemetryFrame must be 78 bytes");

static const uint32_t kWheelRxIds[kWheelCount] = {0x201U, 0x202U, 0x203U,
                                                  0x204U};
static const int8_t kWheelDirs[kWheelCount] = {1, 1, -1, -1};

static DjiMotor s_wheels[kWheelCount];
static DmMotor s_dial;
static DmMotorServiceConfig s_dm_svc_cfg;
static DmMotorServiceTracker s_dm_tracker;
static Chassis s_chassis;
static SeriaLink s_link;

static MotionRamp s_ramp_vx;
static MotionRamp s_ramp_vy;
static MotionRamp s_ramp_omega;
static MotionTrajectory s_dial_traj;
static PidObject s_dial_pos_pid;
static PidObject s_dial_vel_pid;

static volatile uint32_t s_can_rx_count = 0U;

static float s_max_speed = 1.5f;
static float s_max_omega = 3.0f;
static float s_wheel_omega0 = 80.0f;
static float s_wheel_omegac = 20.0f;
static float s_wheel_b0 = 500.0f;
static float s_cur_max = 6.0f;
static float s_dial_pos_kp = 10.0f;
static float s_dial_vel_kp = 0.5f;
static float s_dial_vel_ki = 2.0f;
static float s_dial_torque_max = 3.0f;
static float s_dial_freq = 3.0f;

static bool s_estop = false;
static bool s_safety_tripped = false;
static bool s_clear_err_req = false;
static ChassisJogMode s_jog_mode = kJogNone;
static bool s_jog_dial_en = false;
static bool s_jog_dial_pending_inited = false;
static float s_jog_dial_pending_delta = 0.0f;

static bool s_dial_target_inited = false;
static float s_dial_target_angle = 0.0f;
static bool s_dial_was_enabled = false;
static bool s_fire_armed = false;
static bool s_fire_hold_timing = false;
static uint32_t s_fire_hold_start_ms = 0U;
static uint32_t s_last_shot_ms = 0U;
static uint8_t s_prev_sw1 = kRcSwDown;
static uint8_t s_prev_sw2 = kRcSwDown;
static bool s_prev_wheel_neg = false;
static bool s_prev_wheel_pos = false;

static bool s_has_telemetry_tx = false;
static uint32_t s_last_telemetry_ms = 0U;

static const osThreadAttr_t s_task_attr = {
    .name = "BringupChassis",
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
  float mag = ((float)abs_raw - (float)deadband) / (full_scale - (float)deadband);
  float sign = (raw < 0) ? -1.0f : 1.0f;
  return MathClamp(sign * mag, -1.0f, 1.0f);
}

static void ChassisCanRxCallback(uint32_t std_id, uint8_t *rx_buffer)
{
  if (rx_buffer == NULL)
  {
    return;
  }
  for (uint8_t i = 0U; i < (uint8_t)kWheelCount; ++i)
  {
    if (std_id == kWheelRxIds[i])
    {
      DjiMotorUpdate(&s_wheels[i], rx_buffer);
      s_can_rx_count++;
      return;
    }
  }
  if (std_id == DIAL_RX_ID)
  {
    DmMotorUpdate(&s_dial, rx_buffer);
    s_can_rx_count++;
  }
}

static void ChassisUartRxCallback(uint8_t *rx_buffer, uint16_t rx_length)
{
  SeriaLinkFeedBytes(&s_link, rx_buffer, rx_length);
}

static void ResetWheelRamps(void)
{
  s_ramp_vx.value = 0.0f;
  s_ramp_vy.value = 0.0f;
  s_ramp_omega.value = 0.0f;
}

static void DisableAllWheels(void)
{
  for (uint8_t i = 0U; i < (uint8_t)kWheelCount; ++i)
  {
    DjiMotorDisable(&s_wheels[i]);
    DjiMotorSetLadrcFeedforward(&s_wheels[i], 0.0f, 0.0f, 0.0f);
  }
  ResetWheelRamps();
}

static void ResetDialControllers(float cur_angle)
{
  PidReset(&s_dial_pos_pid);
  PidReset(&s_dial_vel_pid);
  MotionTrajectoryReset(&s_dial_traj, cur_angle, kDialShotDurationS);
  s_dial_target_inited = false;
  s_dial_was_enabled = false;
}

static void ApplyWheelLadrcGains(void)
{
  for (uint8_t i = 0U; i < (uint8_t)kWheelCount; ++i)
  {
    (void)DjiMotorSetLadrcBandwidth(&s_wheels[i], s_wheel_omega0,
                                    s_wheel_omegac);
    (void)DjiMotorSetLadrcB0(&s_wheels[i], s_wheel_b0);
  }
}

static void ApplyCommand(const SeriaRxCommand *cmd, bool jog_mode_allowed,
                         float dial_angle, bool dial_online)
{
  if (cmd->cmd == (uint8_t)kSeriaCmdSetParam)
  {
    switch ((BringupChassisParamId)cmd->param_id)
    {
    case kParamMaxSpeed:
      if (InRange(cmd->value, 0.2f, 3.0f))
      {
        s_max_speed = cmd->value;
      }
      break;
    case kParamMaxOmega:
      if (InRange(cmd->value, 0.5f, 6.0f))
      {
        s_max_omega = cmd->value;
      }
      break;
    case kParamWheelOmega0:
      if (InRange(cmd->value, 10.0f, 300.0f))
      {
        s_wheel_omega0 = cmd->value;
        ApplyWheelLadrcGains();
      }
      break;
    case kParamWheelOmegaC:
      if (InRange(cmd->value, 2.0f, 100.0f))
      {
        s_wheel_omegac = cmd->value;
        ApplyWheelLadrcGains();
      }
      break;
    case kParamWheelB0:
      if (InRange(cmd->value, 10.0f, 2000.0f))
      {
        s_wheel_b0 = cmd->value;
        ApplyWheelLadrcGains();
      }
      break;
    case kParamCurMax:
      if (InRange(cmd->value, 1.0f, 15.0f))
      {
        s_cur_max = cmd->value;
      }
      break;
    case kParamDialPosKp:
      if (InRange(cmd->value, 0.0f, 30.0f))
      {
        s_dial_pos_kp = cmd->value;
        (void)PidSetGains(&s_dial_pos_pid, s_dial_pos_kp, s_dial_pos_pid.ki,
                          s_dial_pos_pid.kd);
      }
      break;
    case kParamDialVelKp:
      if (InRange(cmd->value, 0.0f, 5.0f))
      {
        s_dial_vel_kp = cmd->value;
        (void)PidSetGains(&s_dial_vel_pid, s_dial_vel_kp, s_dial_vel_ki,
                          s_dial_vel_pid.kd);
      }
      break;
    case kParamDialTorqueMax:
      if (InRange(cmd->value, 0.5f, 6.0f))
      {
        s_dial_torque_max = cmd->value;
        s_dial_vel_pid.output_max = s_dial_torque_max;
        s_dial_vel_pid.integral_max = s_dial_torque_max;
      }
      break;
    case kParamDialFreq:
      if (InRange(cmd->value, 1.0f, 12.0f))
      {
        s_dial_freq = cmd->value;
      }
      break;
    default:
      break;
    }
    return;
  }

  if (cmd->cmd == (uint8_t)kSeriaCmdAction)
  {
    switch ((BringupChassisActionId)cmd->param_id)
    {
    case kActionEstop:
      s_estop = true;
      s_jog_mode = kJogNone;
      s_jog_dial_en = false;
      s_jog_dial_pending_inited = false;
      DisableAllWheels();
      ResetDialControllers(dial_angle);
      break;
    case kActionClearFault:
      s_estop = false;
      s_safety_tripped = false;
      s_clear_err_req = true;
      break;
    case kActionStopAll:
      s_jog_mode = kJogNone;
      s_jog_dial_en = false;
      s_jog_dial_pending_inited = false;
      break;
    case kActionJogLf:
      if (jog_mode_allowed && !s_estop && !s_safety_tripped)
      {
        s_jog_mode = kJogLf;
      }
      break;
    case kActionJogLb:
      if (jog_mode_allowed && !s_estop && !s_safety_tripped)
      {
        s_jog_mode = kJogLb;
      }
      break;
    case kActionJogRb:
      if (jog_mode_allowed && !s_estop && !s_safety_tripped)
      {
        s_jog_mode = kJogRb;
      }
      break;
    case kActionJogRf:
      if (jog_mode_allowed && !s_estop && !s_safety_tripped)
      {
        s_jog_mode = kJogRf;
      }
      break;
    case kActionDialHold:
      if (jog_mode_allowed && !s_estop && !s_safety_tripped && dial_online)
      {
        s_jog_dial_en = true;
        s_jog_dial_pending_delta = 0.0f;
        s_jog_dial_pending_inited = false;
      }
      break;
    case kActionDialStepFwd:
      if (jog_mode_allowed && !s_estop && !s_safety_tripped && dial_online)
      {
        s_jog_dial_en = true;
        s_jog_dial_pending_delta += kDialFeedStepRad;
        s_jog_dial_pending_inited = true;
      }
      break;
    case kActionDialStepRev:
      if (jog_mode_allowed && !s_estop && !s_safety_tripped && dial_online)
      {
        s_jog_dial_en = true;
        s_jog_dial_pending_delta -= kDialUnjamStepRad;
        s_jog_dial_pending_inited = true;
      }
      break;
    default:
      break;
    }
  }
}

static bool StepWheelLadrc(uint8_t idx, const DjiMotorSnapshot *snap,
                           float target_rotor_omega, float *cmd_out)
{
  if (snap->guard_state != kPeripheralStateEnabled)
  {
    (void)DjiMotorEnable(&s_wheels[idx]);
  }
  DjiMotorSetLadrcFeedforward(&s_wheels[idx], 0.0f, 0.0f, 0.0f);
  s_wheels[idx].state.given_omega = target_rotor_omega;
  DjiMotorCurrentCalculateWithFeedback(&s_wheels[idx], snap->continuous_angle,
                                       snap->omega);
  float raw_i = s_wheels[idx].state.given_current;
  float clamped_i = MathClamp(raw_i, -s_cur_max, s_cur_max);
  s_wheels[idx].state.given_current = clamped_i;
  DjiMotorTrackOutput(&s_wheels[idx], clamped_i);
  if (cmd_out != NULL)
  {
    *cmd_out = clamped_i;
  }
  return (clamped_i != raw_i);
}

static void BringupChassisTask(void *argument)
{
  (void)argument;
  const float kDt = (float)kControlPeriodMs * 0.001f;

  PeripheralManagerInit();
  Dt7Init();
  UartInit(&huart5, Dt7RxCallback);
  (void)PeripheralManagerRegister(&g_dt7_object.guard, false);

  DjiMotorLadrcConfig ladrc_cfg = {
      .omega_0 = s_wheel_omega0,
      .omega_c = s_wheel_omegac,
      .b0 = s_wheel_b0,
      .period_ms = kControlPeriodMs,
  };
  for (uint8_t i = 0U; i < (uint8_t)kWheelCount; ++i)
  {
    (void)DjiMotorInitLadrc(&s_wheels[i], kDjiMotorM3508, kDjiMotorModeSpeed,
                            &ladrc_cfg);
    s_wheels[i].state.id = kWheelRxIds[i];
    DjiMotorSetDirection(&s_wheels[i], kWheelDirs[i]);
    (void)PeripheralManagerRegister(&s_wheels[i].guard, false);
  }

  DmMotorServiceConfigInit(&s_dm_svc_cfg);
  DmMotorServiceReset(&s_dm_tracker);
  DmMotorInit(&s_dial, kDmMotorTypeJ4310, kDmMotorModeMit, DIAL_TX_ID,
              DIAL_RX_ID);
  DmMotorSetDirection(&s_dial, 1);
  (void)PeripheralManagerRegister(&s_dial.guard, false);

  PidConfig dial_pos_cfg = {
      .kp = s_dial_pos_kp,
      .ki = 0.0f,
      .kd = 0.0f,
      .sampling_time = kDt,
      .inv_dt = 1.0f / kDt,
      .is_derivativeonfeedback_enabled = true,
      .is_antiwindup_enabled = true,
      .output_max = 15.0f,
      .integral_max = 0.5f,
  };
  PidConfig dial_vel_cfg = {
      .kp = s_dial_vel_kp,
      .ki = s_dial_vel_ki,
      .kd = 0.0f,
      .sampling_time = kDt,
      .inv_dt = 1.0f / kDt,
      .is_derivativeonfeedback_enabled = true,
      .is_antiwindup_enabled = true,
      .output_max = s_dial_torque_max,
      .integral_max = s_dial_torque_max,
  };
  PidInit(&s_dial_pos_pid, &dial_pos_cfg);
  PidInit(&s_dial_vel_pid, &dial_vel_cfg);
  MotionTrajectoryReset(&s_dial_traj, 0.0f, kDialShotDurationS);

  ChassisInit(&s_chassis, kMecanumWheel);
  ChassisSetParams(&s_chassis, CHASSIS_LX_M, CHASSIS_LY_M);
  ResetWheelRamps();

  FdcanInit(&hfdcan1, ChassisCanRxCallback);
  (void)SeriaLinkInit(&s_link, &huart7, kSeriaDefaultBaudrate,
                      ChassisUartRxCallback);

  for (;;)
  {
    uint32_t now_ms = HAL_GetTick();
    PeripheralManagerUpdateAll(now_ms);

    Dt7Snapshot rc = {0};
    (void)Dt7GetSnapshot(&rc);
    bool rc_online = PeripheralIsOnline(&g_dt7_object.guard);
    bool mode_rc = rc_online && SwitchIsMid(rc.rocker.sw2);
    bool mode_jog = rc_online && SwitchIsUp(rc.rocker.sw2);

    DjiMotorSnapshot w_snaps[kWheelCount];
    bool w_online[kWheelCount] = {false};
    float max_temp = 0.0f;
    for (uint8_t i = 0U; i < (uint8_t)kWheelCount; ++i)
    {
      memset(&w_snaps[i], 0, sizeof(w_snaps[i]));
      (void)DjiMotorGetSnapshot(&s_wheels[i], &w_snaps[i]);
      w_online[i] = PeripheralIsOnline(&s_wheels[i].guard);
      if (w_online[i] && isfinite(w_snaps[i].temperature) &&
          w_snaps[i].temperature > max_temp)
      {
        max_temp = w_snaps[i].temperature;
      }
    }

    DmMotorSnapshot dial_snap = {0};
    (void)DmMotorGetSnapshot(&s_dial, &dial_snap);
    bool dial_online =
        PeripheralIsOnline(&s_dial.guard) && dial_snap.angle_initialized;
    bool dial_fault =
        (dial_snap.guard_state == kPeripheralStateFault) ||
        (dial_online && DmMotorErrorIsFault(dial_snap.error_code));
    float dial_angle = dial_online ? SanitizeFloat(dial_snap.angle) : 0.0f;
    float dial_omega = dial_online ? SanitizeFloat(dial_snap.omega) : 0.0f;
    float dial_temp =
        dial_online
            ? fmaxf(SanitizeFloat(dial_snap.temperature_mos),
                    SanitizeFloat(dial_snap.temperature_rotor))
            : 0.0f;
    if (dial_temp > max_temp)
    {
      max_temp = dial_temp;
    }

    if (!mode_jog)
    {
      s_jog_mode = kJogNone;
      s_jog_dial_en = false;
      s_jog_dial_pending_inited = false;
    }

    SeriaRxCommand cmd;
    while (SeriaLinkPollCommand(&s_link, &cmd))
    {
      ApplyCommand(&cmd, mode_jog, dial_angle, dial_online);
    }

    // 遥控器 SW1 下位 + 拨轮负向边沿：清除急停/保护并向拨弹盘发 0xFB 清错脉冲
    bool wheel_neg =
        mode_rc && SwitchIsDown(rc.rocker.sw1) &&
        (rc.rocker.wheel < -kWheelThreshold);
    if (wheel_neg && !s_prev_wheel_neg)
    {
      s_safety_tripped = false;
      s_clear_err_req = true;
    }
    s_prev_wheel_neg = wheel_neg;

    bool wheel_pos =
        mode_rc && SwitchIsMid(rc.rocker.sw1) &&
        (rc.rocker.wheel > kWheelThreshold);

    // 过温或运行中 DM4310 故障保护锁存
    bool any_en_req =
        (mode_rc || (mode_jog && (s_jog_mode != kJogNone || s_jog_dial_en)));
    if (any_en_req && !s_estop)
    {
      if (max_temp >= kMaxSafeTempC || (dial_fault && (s_jog_dial_en || (mode_rc && !SwitchIsDown(rc.rocker.sw1)))))
      {
        s_safety_tripped = true;
      }
    }

    bool system_safe = !rc_online || SwitchIsDown(rc.rocker.sw2) || s_estop ||
                       s_safety_tripped;
    bool chassis_en = false;
    bool dial_en = false;
    bool cur_sat = false;
    float w_cur_sum = 0.0f;
    float dial_torque_cmd = 0.0f;

    if (system_safe)
    {
      s_jog_mode = kJogNone;
      s_jog_dial_en = false;
      s_jog_dial_pending_inited = false;
      s_fire_armed = false;
      s_fire_hold_timing = false;
      DisableAllWheels();
      ResetDialControllers(dial_angle);
    }
    else if (mode_rc)
    {
      // 1. 四轮麦轮遥控直控（SW2 中位）
      float nx = NormalizeStick(rc.rocker.ch3, kRcDeadband, kRcFullScale);
      float ny = -NormalizeStick(rc.rocker.ch2, kRcDeadband, kRcFullScale);
      float mag = sqrtf(nx * nx + ny * ny);
      if (mag > 1.0f)
      {
        nx /= mag;
        ny /= mag;
      }
      float nw = -NormalizeStick(rc.rocker.ch0, kRcDeadband, kRcFullScale);

      float vx = MotionRampUpdate(&s_ramp_vx, nx * s_max_speed, kVxRiseRate,
                                  kVxFallRate, kDt);
      float vy = MotionRampUpdate(&s_ramp_vy, ny * s_max_speed, kVyRiseRate,
                                  kVyFallRate, kDt);
      float wz = MotionRampUpdate(&s_ramp_omega, nw * s_max_omega,
                                  kOmegaRiseRate, kOmegaFallRate, kDt);

      // 实车麦轮横移方向取反，前后与旋转保持不变
      ChassisSetVelocity(&s_chassis, vx, -vy, wz);
      ChassisUpdateState(&s_chassis);

      float desired_rotor[kWheelCount] = {0};
      float scale = 1.0f;
      for (uint8_t i = 0U; i < (uint8_t)kWheelCount; ++i)
      {
        desired_rotor[i] =
            (s_chassis.state.wheel_speed[i] / CHASSIS_WHEEL_RADIUS_M) *
            APP_M3508_GEAR_RATIO;
        float r = fabsf(desired_rotor[i]) / kMaxWheelRotorOmega;
        if (r > scale)
        {
          scale = r;
        }
      }
      float inv_scale = 1.0f / scale;

      for (uint8_t i = 0U; i < (uint8_t)kWheelCount; ++i)
      {
        if (w_online[i])
        {
          float cmd_i = 0.0f;
          if (StepWheelLadrc(i, &w_snaps[i], desired_rotor[i] * inv_scale,
                             &cmd_i))
          {
            cur_sat = true;
          }
          w_cur_sum += fabsf(cmd_i);
          chassis_en = true;
        }
        else
        {
          DjiMotorDisable(&s_wheels[i]);
        }
      }

      // 2. 拨弹盘独立控制（SW1 下位失能、中位保持/拨轮反转、上位单发/长按连发）
      if (s_prev_sw2 != kRcSwMid)
      {
        s_fire_armed = !SwitchIsUp(rc.rocker.sw1);
        s_fire_hold_timing = false;
      }

      if (SwitchIsDown(rc.rocker.sw1))
      {
        s_fire_armed = true;
        s_fire_hold_timing = false;
        ResetDialControllers(dial_angle);
      }
      else if (dial_online && !dial_fault)
      {
        dial_en = true;
        if (!s_dial_target_inited)
        {
          s_dial_target_angle = dial_angle;
          MotionTrajectoryReset(&s_dial_traj, s_dial_target_angle,
                                kDialShotDurationS);
          s_dial_target_inited = true;
        }
        if (SwitchIsMid(rc.rocker.sw1))
        {
          s_fire_armed = true;
          s_fire_hold_timing = false;
          if (wheel_pos && !s_prev_wheel_pos)
          {
            s_dial_target_angle -= kDialUnjamStepRad;
          }
        }
        else if (SwitchIsUp(rc.rocker.sw1) && s_fire_armed)
        {
          uint32_t period_ms = (uint32_t)(1000.0f / s_dial_freq);
          if (period_ms < 50U)
          {
            period_ms = 50U;
          }
          if (s_prev_sw1 != kRcSwUp)
          {
            s_dial_target_angle += kDialFeedStepRad;
            s_fire_hold_timing = true;
            s_fire_hold_start_ms = now_ms;
            s_last_shot_ms = now_ms;
          }
          else if (s_fire_hold_timing &&
                   (uint32_t)(now_ms - s_fire_hold_start_ms) >= kBurstHoldMs &&
                   (uint32_t)(now_ms - s_last_shot_ms) >= period_ms &&
                   fabsf(s_dial_target_angle - dial_angle) <
                       0.5f * kDialFeedStepRad)
          {
            s_dial_target_angle += kDialFeedStepRad;
            s_last_shot_ms = now_ms;
          }
        }
      }
      else
      {
        ResetDialControllers(dial_angle);
      }
    }
    else if (mode_jog)
    {
      ResetWheelRamps();
      for (uint8_t i = 0U; i < (uint8_t)kWheelCount; ++i)
      {
        bool active_wheel = ((uint8_t)s_jog_mode == (i + 1U)) && w_online[i];
        if (active_wheel)
        {
          float cmd_i = 0.0f;
          if (StepWheelLadrc(i, &w_snaps[i], kWheelJogRotorOmega, &cmd_i))
          {
            cur_sat = true;
          }
          w_cur_sum += fabsf(cmd_i);
          chassis_en = true;
        }
        else
        {
          DjiMotorDisable(&s_wheels[i]);
          DjiMotorSetLadrcFeedforward(&s_wheels[i], 0.0f, 0.0f, 0.0f);
        }
      }

      if (s_jog_dial_en && dial_online && !dial_fault)
      {
        dial_en = true;
        if (!s_dial_target_inited)
        {
          s_dial_target_angle = dial_angle;
          MotionTrajectoryReset(&s_dial_traj, s_dial_target_angle,
                                kDialShotDurationS);
          s_dial_target_inited = true;
        }
        if (s_jog_dial_pending_inited)
        {
          s_dial_target_angle += s_jog_dial_pending_delta;
          s_jog_dial_pending_delta = 0.0f;
          s_jog_dial_pending_inited = false;
        }
      }
      else
      {
        ResetDialControllers(dial_angle);
      }
    }

    s_prev_wheel_pos = wheel_pos;
    s_prev_sw1 = rc.rocker.sw1;
    s_prev_sw2 = rc.rocker.sw2;

    // 拨弹盘位置/速度串级 PID 闭环计算
    if (dial_en && dial_snap.guard_state == kPeripheralStateEnabled)
    {
      if (!s_dial_was_enabled)
      {
        PidReset(&s_dial_pos_pid);
        PidReset(&s_dial_vel_pid);
        MotionTrajectoryReset(&s_dial_traj, dial_angle, kDialShotDurationS);
        s_dial_target_angle = dial_angle;
        s_dial_was_enabled = true;
      }
      MotionTrajectoryUpdate(&s_dial_traj, s_dial_target_angle, kDt);
      float pos_ref = s_dial_traj.position;
      float vel_ref = PidCalculate(&s_dial_pos_pid, pos_ref, dial_angle);
      float raw_tau = PidCalculate(&s_dial_vel_pid, vel_ref, dial_omega);
      dial_torque_cmd =
          MathClamp(raw_tau, -s_dial_torque_max, s_dial_torque_max);
      if (dial_torque_cmd != raw_tau && s_dial_vel_pid.is_antiwindup_enabled &&
          s_dial_vel_pid.inv_dt > 0.0f)
      {
        PidTrackOutput(&s_dial_vel_pid, dial_torque_cmd - raw_tau,
                       s_dial_vel_pid.inv_dt);
      }
    }
    else
    {
      s_dial_was_enabled = false;
      PidReset(&s_dial_pos_pid);
      PidReset(&s_dial_vel_pid);
      dial_torque_cmd = 0.0f;
    }

    // FDCAN1 发送：4×M3508 组发 0x200 + 拨弹盘 DM4310 MIT/特殊帧 0x003
    DjiMotor *group[kWheelCount] = {&s_wheels[0], &s_wheels[1], &s_wheels[2],
                                    &s_wheels[3]};
    uint8_t wheel_tx[8] = {0};
    DjiMotorPackCurrentGroup(group, kWheelCount, CHASSIS_GROUP_TX_ID, wheel_tx);
    (void)FdcanTransmit(&hfdcan1, wheel_tx, 8U, CHASSIS_GROUP_TX_ID);

    uint32_t dm_tx_id = 0U;
    uint8_t dm_tx[8] = {0};
    bool should_tx_dm = false;
    bool clear_req = s_clear_err_req;
    s_clear_err_req = false;
    (void)DmMotorServiceStep(&s_dial, &s_dm_tracker, &s_dm_svc_cfg, dial_en,
                             clear_req, 0.0f, 0.0f, 0.0f, 0.0f,
                             dial_torque_cmd, now_ms, &dm_tx_id, dm_tx,
                             &should_tx_dm);
    if (should_tx_dm)
    {
      (void)FdcanTransmit(&hfdcan1, dm_tx, 8U, dm_tx_id);
    }

    // 50 Hz 上行 78 B Custom Struct 遥测（UART7 @ 115200 bps）
    if (!s_has_telemetry_tx ||
        (uint32_t)(now_ms - s_last_telemetry_ms) >= kTelemetryPeriodMs)
    {
      s_last_telemetry_ms = now_ms;
      s_has_telemetry_tx = true;

      uint16_t status = 0U;
      if (rc_online)
      {
        status |= (uint16_t)kChassisStatusRcOk;
      }
      if (w_online[kWheelLf])
      {
        status |= (uint16_t)kChassisStatusLfOk;
      }
      if (w_online[kWheelLb])
      {
        status |= (uint16_t)kChassisStatusLbOk;
      }
      if (w_online[kWheelRb])
      {
        status |= (uint16_t)kChassisStatusRbOk;
      }
      if (w_online[kWheelRf])
      {
        status |= (uint16_t)kChassisStatusRfOk;
      }
      if (dial_online)
      {
        status |= (uint16_t)kChassisStatusDialOk;
      }
      if (chassis_en)
      {
        status |= (uint16_t)kChassisStatusChassisEn;
      }
      if (dial_en)
      {
        status |= (uint16_t)kChassisStatusDialEn;
      }
      if (s_estop)
      {
        status |= (uint16_t)kChassisStatusEstop;
      }
      if (s_safety_tripped)
      {
        status |= (uint16_t)kChassisStatusTrip;
      }
      if (mode_rc)
      {
        status |= (uint16_t)kChassisStatusModeRc;
      }
      if (mode_jog)
      {
        status |= (uint16_t)kChassisStatusModeJog;
      }
      if (dial_fault)
      {
        status |= (uint16_t)kChassisStatusDialErr;
      }
      if (cur_sat)
      {
        status |= (uint16_t)kChassisStatusCurSat;
      }

      BringupChassisTelemetryFrame frame;
      memset(&frame, 0, sizeof(frame));
      frame.t_ms = now_ms;
      frame.status_bits = status;
      frame.rc_ch3 = (float)rc.rocker.ch3;
      frame.rc_ch2 = (float)rc.rocker.ch2;
      frame.rc_ch0 = (float)rc.rocker.ch0;
      frame.rc_sw = (float)(rc.rocker.sw2 * 10U + rc.rocker.sw1);
      frame.rc_wheel = (float)rc.rocker.wheel;
      frame.w_lf_omega =
          w_online[kWheelLf]
              ? SanitizeFloat(w_snaps[kWheelLf].omega / APP_M3508_GEAR_RATIO)
              : 0.0f;
      frame.w_lb_omega =
          w_online[kWheelLb]
              ? SanitizeFloat(w_snaps[kWheelLb].omega / APP_M3508_GEAR_RATIO)
              : 0.0f;
      frame.w_rb_omega =
          w_online[kWheelRb]
              ? SanitizeFloat(w_snaps[kWheelRb].omega / APP_M3508_GEAR_RATIO)
              : 0.0f;
      frame.w_rf_omega =
          w_online[kWheelRf]
              ? SanitizeFloat(w_snaps[kWheelRf].omega / APP_M3508_GEAR_RATIO)
              : 0.0f;
      frame.w_cur_sum = SanitizeFloat(w_cur_sum);
      frame.dial_ref = dial_en ? SanitizeFloat(s_dial_target_angle) : dial_angle;
      frame.dial_angle = dial_angle;
      frame.dial_omega = dial_omega;
      frame.dial_torque = SanitizeFloat(dial_torque_cmd);
      frame.max_temp = SanitizeFloat(max_temp);
      frame.can_rx_cnt = s_can_rx_count;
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
  board_init_fdcan1();
  board_init_uart5();
  board_init_uart7();
}

void BoardRtosInit(void)
{
  (void)osThreadNew(BringupChassisTask, NULL, &s_task_attr);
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
