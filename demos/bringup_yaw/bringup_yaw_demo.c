/**
 * @file bringup_yaw_demo.c
 * @brief 单独 FDCAN2 Yaw 轴调试固件（已装滑环无限位 + DT7 右摇杆控速 + 默认安全失能 + 串级 PID + Han TD + DM4310 MIT kd 阻尼）
 * @note
 * - 硬件：FDCAN2（Yaw DM4310 MIT，tx=0x01 / rx=0x11 / 默认 dir=+1），UART5（DT7 DBUS 右摇杆左右 ch0 控速），UART7（seria 115200 bps / 100 Hz）。
 * - 安全：上电默认失能（0xFD）；已装滑环不设角度软限位，保留超速/过温/故障/断线护栏并锁存 TRIP；DT7 在线时 SW2 下位强制失能、断连自动退出使能。
 * - 零位：未手动置零前以首帧角度作临时基准防跳变；在失能态对准正前方后点击 "设为正前方零位" 锁存 zero_angle。
 */

#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "task.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "alg_conversion.h"
#include "alg_pid.h"
#include "alg_td_nl.h"
#include "app_seria_link.h"
#include "board_config.h"
#include "bsp_fdcan.h"
#include "bsp_uart.h"
#include "dev_dji_dt7.h"
#include "dev_dm_motor.h"
#include "dev_peripheral.h"

#define YAW_TX_ID 0x01U
#define YAW_RX_ID 0x11U

static const float kRadToDeg = 57.2957795130823208768f;
static const float kYawMaxSafeOmega = 8.0f;
static const float kYawMaxSafeTempC = 75.0f;
static const float kYawTdH = 0.015f;
static const int16_t kRcDeadband = 15;
static const float kRcFullScale = 660.0f;
static const int16_t kRcWheelThreshold = 300;
static const float kYawDefaultRcRateRadS = 1.5f;
static const float kYawTargetSliderMinRad = -31.42f;
static const float kYawTargetSliderMaxRad = 31.42f;

enum
{
  kControlPeriodMs = 1U,
  kTelemetryPeriodMs = 10U, // 100 Hz @ 115200 bps (62 B * 100 = 6.2 KB/s)
};

typedef enum
{
  kYawStatusOnline = (1U << 0),
  kYawStatusEnabled = (1U << 1),
  kYawStatusEstop = (1U << 2),
  kYawStatusTrip = (1U << 3),
  kYawStatusDmFault = (1U << 4),
  kYawStatusAtTarget = (1U << 5),
  kYawStatusTorqSat = (1U << 6),
  kYawStatusZeroSet = (1U << 7),
  kYawStatusDirNeg = (1U << 8),
  kYawStatusMitKdOn = (1U << 9),
  kYawStatusRcOnline = (1U << 10),
  kYawStatusRcActive = (1U << 11),
} BringupYawStatusBit;

typedef enum
{
  kYawParamTargetRad = 0x01U,
  kYawParamPosKp = 0x02U,
  kYawParamVelKp = 0x03U,
  kYawParamVelKi = 0x04U,
  kYawParamMitKd = 0x05U,
  kYawParamTdR = 0x06U,
  kYawParamTorqueMax = 0x07U,
  kYawParamStepAmpRad = 0x08U,
  kYawParamRcYawRate = 0x09U,
} BringupYawParamId;

typedef enum
{
  kYawActionEstop = 0x01U,
  kYawActionClearFault = 0x02U,
  kYawActionDisable = 0x03U,
  kYawActionEnableHold = 0x04U,
  kYawActionEnableZero = 0x05U,
  kYawActionSetZeroHere = 0x06U,
  kYawActionStepTest = 0x07U,
  kYawActionFlipDir = 0x08U,
} BringupYawActionId;

#pragma pack(push, 1)

// 62 B 上行帧：2B head + 58B payload (CH0..CH14) + 2B CRC16-Modbus LE
typedef struct
{
  uint8_t head[2];      // {0xAA, 0x55}
  uint32_t t_ms;        // CH0: 毫秒时间戳 (ms)
  uint16_t status_bits; // CH1: BringupYawStatusBit
  float target_rad;     // CH2: TD 平滑后的位置参考 (rad)
  float axis_rad;       // CH3: 相对零位角 (rad)
  float axis_deg;       // CH4: 相对零位角 (deg)
  float omega;          // CH5: 电机角速度 (rad/s)
  float torque_cmd;     // CH6: 串级 PID 下发力矩 (Nm)
  float torque_fb;      // CH7: 电机反馈力矩 (Nm)
  float pos_err_deg;    // CH8: 位置误差 (deg)
  float raw_rad;        // CH9: 电机当前原始角 (rad, 乘当前 dir)
  float zero_angle;     // CH10: 当前基准 zero_angle (rad)
  float dm_err_code;    // CH11: DM4310 原始 error_code (0..15)
  float temp_max;       // CH12: MOS/转子最高温度 (degC)
  float mit_kd_val;     // CH13: 当前生效的 MIT 本地阻尼 kd
  uint32_t rx_count;    // CH14: FDCAN2 累计接收帧数
  uint16_t crc16;       // CRC16-Modbus LE
} BringupYawTelemetryFrame;

#pragma pack(pop)

_Static_assert(sizeof(BringupYawTelemetryFrame) == 62U,
               "BringupYawTelemetryFrame must be 62 bytes");

static DmMotor s_motor;
static DmMotorServiceTracker s_tracker;
static DmMotorServiceConfig s_svc_cfg;
static SeriaLink s_link;
static volatile uint32_t s_rx_count = 0U;

static PidObject s_pos_pid;
static PidObject s_vel_pid;
static TdNlObject s_yaw_td;

static bool s_enable_req = false;
static bool s_enable_to_zero = false;
static bool s_estop = false;
static bool s_safety_tripped = false;
static bool s_clear_err_req = false;
static bool s_was_closed_loop = false;
static bool s_zero_inited = false;
static bool s_zero_manually_set = false;
static bool s_has_telemetry_tx = false;
static uint32_t s_last_telemetry_ms = 0U;

static int8_t s_motor_dir = 1;
static int8_t s_step_sign = 1;
static float s_zero_angle = 0.0f;
static float s_target_rad = 0.0f;
static float s_mit_kd = 0.0f;
static float s_td_r = 40.0f;
static float s_torque_max = 2.0f;
static float s_step_amp_rad = 0.30f;
static float s_rc_yaw_rate_max = 1.5f;
static bool s_prev_dt7_online = false;
static uint8_t s_prev_sw2 = kRcSwDown;
static bool s_prev_wheel_clear = false;

static const osThreadAttr_t s_task_attr = {
    .name = "BringupYaw",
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

static void ResetTd(float pos)
{
  s_yaw_td.x1 = SanitizeFloat(pos);
  s_yaw_td.x2 = 0.0f;
  s_yaw_td.fh = 0.0f;
}

static void YawCanRxCallback(uint32_t std_id, uint8_t *rx_buffer)
{
  if (std_id != YAW_RX_ID || rx_buffer == NULL)
  {
    return;
  }
  DmMotorUpdate(&s_motor, rx_buffer);
  s_rx_count++;
}

static void YawUartRxCallback(uint8_t *rx_buffer, uint16_t rx_length)
{
  SeriaLinkFeedBytes(&s_link, rx_buffer, rx_length);
}

static void ProcessCommands(const DmMotorSnapshot *snap, bool motor_online,
                            float axis_rad, bool closed_loop_req)
{
  SeriaRxCommand cmd;
  while (SeriaLinkPollCommand(&s_link, &cmd))
  {
    if (cmd.cmd == (uint8_t)kSeriaCmdSetParam)
    {
      switch (cmd.param_id)
      {
      case kYawParamTargetRad:
        if (InRange(cmd.value, kYawTargetSliderMinRad, kYawTargetSliderMaxRad))
        {
          s_target_rad = cmd.value;
        }
        break;
      case kYawParamPosKp:
        if (InRange(cmd.value, 0.0f, 25.0f))
        {
          s_pos_pid.kp = cmd.value;
        }
        break;
      case kYawParamVelKp:
        if (InRange(cmd.value, 0.0f, 3.0f))
        {
          s_vel_pid.kp = cmd.value;
        }
        break;
      case kYawParamVelKi:
        if (InRange(cmd.value, 0.0f, 5.0f))
        {
          s_vel_pid.ki = cmd.value;
          if (cmd.value <= 0.0f)
          {
            s_vel_pid.error_sum = 0.0f;
          }
        }
        break;
      case kYawParamMitKd:
        if (InRange(cmd.value, 0.0f, 2.0f))
        {
          s_mit_kd = cmd.value;
        }
        break;
      case kYawParamTdR:
        if (InRange(cmd.value, 5.0f, 200.0f))
        {
          s_td_r = cmd.value;
          s_yaw_td.r = cmd.value;
        }
        break;
      case kYawParamTorqueMax:
        if (InRange(cmd.value, 0.5f, 6.0f))
        {
          s_torque_max = cmd.value;
          s_vel_pid.output_max = cmd.value;
        }
        break;
      case kYawParamStepAmpRad:
        if (InRange(cmd.value, 0.05f, 1.00f))
        {
          s_step_amp_rad = cmd.value;
        }
        break;
      case kYawParamRcYawRate:
        if (InRange(cmd.value, 0.2f, 4.0f))
        {
          s_rc_yaw_rate_max = cmd.value;
        }
        break;
      default:
        break;
      }
    }
    else if (cmd.cmd == (uint8_t)kSeriaCmdAction)
    {
      switch (cmd.param_id)
      {
      case kYawActionEstop:
        s_estop = true;
        s_enable_req = false;
        s_enable_to_zero = false;
        break;
      case kYawActionClearFault:
        s_estop = false;
        s_safety_tripped = false;
        s_enable_req = false;
        s_enable_to_zero = false;
        s_clear_err_req = true;
        break;
      case kYawActionDisable:
        s_enable_req = false;
        s_enable_to_zero = false;
        break;
      case kYawActionEnableHold:
        if (motor_online && !s_estop && !s_safety_tripped &&
            !DmMotorErrorIsFault(snap->error_code))
        {
          s_enable_to_zero = false;
          s_target_rad = axis_rad;
          s_enable_req = true;
        }
        break;
      case kYawActionEnableZero:
        if (motor_online && !s_estop && !s_safety_tripped &&
            !DmMotorErrorIsFault(snap->error_code))
        {
          s_enable_to_zero = true;
          s_target_rad = axis_rad - MathWrapPi(axis_rad);
          s_enable_req = true;
        }
        break;
      case kYawActionSetZeroHere:
        if (!closed_loop_req && motor_online && snap->angle_initialized)
        {
          s_zero_angle = snap->angle;
          s_zero_inited = true;
          s_zero_manually_set = true;
          s_target_rad = 0.0f;
          ResetTd(0.0f);
        }
        break;
      case kYawActionStepTest:
        if (closed_loop_req && !s_estop && !s_safety_tripped)
        {
          s_target_rad += (float)s_step_sign * s_step_amp_rad;
          s_step_sign = (int8_t)(-s_step_sign);
        }
        break;
      case kYawActionFlipDir:
        if (!closed_loop_req)
        {
          s_motor_dir = (int8_t)(-s_motor_dir);
          DmMotorSetDirection(&s_motor, s_motor_dir);
          s_zero_inited = false;
          s_zero_manually_set = false;
          s_zero_angle = 0.0f;
          s_target_rad = 0.0f;
          ResetTd(0.0f);
        }
        break;
      default:
        break;
      }
    }
  }
}

static void BringupYawTask(void *argument)
{
  (void)argument;

  PeripheralManagerInit();

  (void)SeriaLinkInit(&s_link, &huart7, kSeriaDefaultBaudrate,
                      YawUartRxCallback);

  Dt7Init();
  UartInit(&huart5, Dt7RxCallback);
  (void)PeripheralManagerRegister(&g_dt7_object.guard, false);

  DmMotorInit(&s_motor, kDmMotorTypeJ4310, kDmMotorModeMit, YAW_TX_ID,
              YAW_RX_ID);
  DmMotorSetDirection(&s_motor, s_motor_dir);
  (void)PeripheralManagerRegister(&s_motor.guard, false);

  DmMotorServiceConfigInit(&s_svc_cfg);
  DmMotorServiceReset(&s_tracker);
  s_rc_yaw_rate_max = kYawDefaultRcRateRadS;

  PidConfig pos_cfg = {
      .kp = 10.0f,
      .ki = 0.0f,
      .kd = 0.0f,
      .sampling_time = (float)kControlPeriodMs * 0.001f,
      .inv_dt = 1000.0f / (float)kControlPeriodMs,
      .is_derivativeonfeedback_enabled = true,
      .is_antiwindup_enabled = true,
      .output_max = 12.0f,
      .integral_max = 1.0f,
  };
  PidConfig vel_cfg = {
      .kp = 0.12f,
      .ki = 0.3f,
      .kd = 0.0f,
      .sampling_time = (float)kControlPeriodMs * 0.001f,
      .inv_dt = 1000.0f / (float)kControlPeriodMs,
      .is_derivativeonfeedback_enabled = true,
      .is_antiwindup_enabled = true,
      .output_max = s_torque_max,
      .integral_max = 1.0f,
  };
  PidInit(&s_pos_pid, &pos_cfg);
  PidInit(&s_vel_pid, &vel_cfg);
  TdNlInit(&s_yaw_td, s_td_r, kYawTdH);

  // 启动即强制默认失能
  s_enable_req = false;
  s_enable_to_zero = false;
  s_was_closed_loop = false;

  FdcanInit(&hfdcan2, YawCanRxCallback);

  for (;;)
  {
    uint32_t now_ms = HAL_GetTick();
    PeripheralManagerUpdateAll(now_ms);

    DmMotorSnapshot snap = {0};
    (void)DmMotorGetSnapshot(&s_motor, &snap);

    bool motor_online = (snap.guard_state == kPeripheralStateDisabled) ||
                        (snap.guard_state == kPeripheralStateEnabled);
    bool motor_fault = DmMotorErrorIsFault(snap.error_code) ||
                       (snap.guard_state == kPeripheralStateFault);

    if (motor_online && snap.angle_initialized && !s_zero_inited)
    {
      s_zero_angle = snap.angle;
      s_zero_inited = true;
      ResetTd(0.0f);
    }

    float axis_rad = (motor_online && snap.angle_initialized)
                         ? (snap.angle - s_zero_angle)
                         : 0.0f;
    float omega = motor_online ? snap.omega : 0.0f;
    float max_temp = fmaxf(snap.temperature_mos, snap.temperature_rotor);

    Dt7Snapshot rc = {0};
    bool has_rc = Dt7GetSnapshot(&rc);
    bool dt7_online = has_rc &&
                      ((rc.guard_state == kPeripheralStateDisabled) ||
                       (rc.guard_state == kPeripheralStateEnabled));

    if (s_prev_dt7_online && !dt7_online)
    {
      s_enable_req = false;
      s_enable_to_zero = false;
    }

    bool wheel_clear_active = dt7_online && SwitchIsDown(rc.rocker.sw2) &&
                              SwitchIsDown(rc.rocker.sw1) &&
                              (rc.rocker.wheel < -kRcWheelThreshold);
    if (wheel_clear_active && !s_prev_wheel_clear)
    {
      s_estop = false;
      s_safety_tripped = false;
      s_enable_req = false;
      s_enable_to_zero = false;
      s_clear_err_req = true;
    }
    s_prev_wheel_clear = wheel_clear_active;

    bool rc_active = false;
    if (dt7_online)
    {
      if (SwitchIsDown(rc.rocker.sw2))
      {
        s_enable_req = false;
        s_enable_to_zero = false;
        rc_active = false;
      }
      else
      {
        if (s_prev_sw2 == kRcSwDown)
        {
          s_enable_to_zero = false;
        }
        rc_active = !s_estop && !s_safety_tripped;
      }
    }
    s_prev_dt7_online = dt7_online;
    s_prev_sw2 = dt7_online ? rc.rocker.sw2 : kRcSwDown;

    bool enable_req = rc_active || s_enable_req;
    ProcessCommands(&snap, motor_online, axis_rad, enable_req);
    enable_req = (rc_active && !s_estop && !s_safety_tripped) || s_enable_req;

    // 仅在使能请求生效时执行超速/过温/故障/断线护栏（已装滑环不设角度软限位）
    if (enable_req)
    {
      bool motor_lost = !motor_online || !snap.angle_initialized;
      bool over_speed = (fabsf(omega) > kYawMaxSafeOmega);
      bool over_temp = (max_temp >= kYawMaxSafeTempC);
      if (motor_lost || over_speed || over_temp || motor_fault || s_estop)
      {
        s_safety_tripped = true;
        s_enable_req = false;
        s_enable_to_zero = false;
        rc_active = false;
        enable_req = false;
      }
    }

    bool active = enable_req && motor_online && !s_estop &&
                  !s_safety_tripped && !motor_fault;
    float torque_cmd = 0.0f;
    float td_ref_rad = s_target_rad;
    float active_mit_kd = 0.0f;
    bool torq_sat = false;

    if (active && snap.guard_state == kPeripheralStateEnabled)
    {
      float dt = (float)kControlPeriodMs * 0.001f;
      if (!s_was_closed_loop)
      {
        PidReset(&s_pos_pid);
        PidReset(&s_vel_pid);
        s_target_rad =
            s_enable_to_zero ? (axis_rad - MathWrapPi(axis_rad)) : axis_rad;
        ResetTd(axis_rad);
        s_was_closed_loop = true;
      }

      if (rc_active)
      {
        float nyaw = -NormalizeStick(rc.rocker.ch0, kRcDeadband, kRcFullScale);
        if (nyaw != 0.0f)
        {
          s_target_rad += nyaw * s_rc_yaw_rate_max * dt;
        }
      }

      s_yaw_td.r = s_td_r;
      TdNlUpdate(&s_yaw_td, s_target_rad, dt);
      td_ref_rad = s_yaw_td.x1;

      float vel_ff = 0.9f * s_yaw_td.x2;
      float vel_ref =
          MathClamp(PidCalculate(&s_pos_pid, td_ref_rad, axis_rad) + vel_ff,
                    -12.0f, 12.0f);
      float raw_torque = PidCalculate(&s_vel_pid, vel_ref, omega);
      torque_cmd = MathClamp(raw_torque, -s_torque_max, s_torque_max);
      torq_sat = s_vel_pid.is_saturated ||
                 (fabsf(raw_torque) > s_torque_max + 1e-4f);
      active_mit_kd = s_mit_kd;
    }
    else
    {
      PidReset(&s_pos_pid);
      PidReset(&s_vel_pid);
      ResetTd(axis_rad);
      s_was_closed_loop = false;
      torque_cmd = 0.0f;
      active_mit_kd = 0.0f;
    }

    uint32_t tx_id = 0U;
    uint8_t tx_data[8] = {0};
    bool should_tx = false;
    bool clear_req = s_clear_err_req;
    s_clear_err_req = false;

    // 关键：MIT 模式 kp=0，kd 传入可调本地 20 kHz 黏性阻尼以主动抑制过冲
    (void)DmMotorServiceStep(&s_motor, &s_tracker, &s_svc_cfg, active,
                             clear_req, 0.0f, active_mit_kd, 0.0f, 0.0f,
                             torque_cmd, now_ms, &tx_id, tx_data, &should_tx);
    if (should_tx)
    {
      (void)FdcanTransmit(&hfdcan2, tx_data, 8U, tx_id);
    }

    if (!s_has_telemetry_tx ||
        (uint32_t)(now_ms - s_last_telemetry_ms) >= kTelemetryPeriodMs)
    {
      s_last_telemetry_ms = now_ms;
      s_has_telemetry_tx = true;

      uint16_t status = 0U;
      if (motor_online)
      {
        status |= (uint16_t)kYawStatusOnline;
      }
      if (active && snap.guard_state == kPeripheralStateEnabled)
      {
        status |= (uint16_t)kYawStatusEnabled;
      }
      if (s_estop)
      {
        status |= (uint16_t)kYawStatusEstop;
      }
      if (s_safety_tripped)
      {
        status |= (uint16_t)kYawStatusTrip;
      }
      if (motor_fault)
      {
        status |= (uint16_t)kYawStatusDmFault;
      }
      float err_rad = td_ref_rad - axis_rad;
      if (active && fabsf(err_rad) < 0.02f && fabsf(omega) < 0.1f)
      {
        status |= (uint16_t)kYawStatusAtTarget;
      }
      if (torq_sat)
      {
        status |= (uint16_t)kYawStatusTorqSat;
      }
      if (s_zero_manually_set)
      {
        status |= (uint16_t)kYawStatusZeroSet;
      }
      if (s_motor_dir < 0)
      {
        status |= (uint16_t)kYawStatusDirNeg;
      }
      if (s_mit_kd > 0.001f)
      {
        status |= (uint16_t)kYawStatusMitKdOn;
      }
      if (dt7_online)
      {
        status |= (uint16_t)kYawStatusRcOnline;
      }
      if (rc_active && active && snap.guard_state == kPeripheralStateEnabled)
      {
        status |= (uint16_t)kYawStatusRcActive;
      }

      BringupYawTelemetryFrame frame;
      memset(&frame, 0, sizeof(frame));
      frame.head[0] = (uint8_t)kSeriaFrameHead0;
      frame.head[1] = (uint8_t)kSeriaFrameHead1;
      frame.t_ms = now_ms;
      frame.status_bits = status;
      frame.target_rad = SanitizeFloat(active ? td_ref_rad : axis_rad);
      frame.axis_rad = SanitizeFloat(axis_rad);
      frame.axis_deg = SanitizeFloat(axis_rad * kRadToDeg);
      frame.omega = SanitizeFloat(omega);
      frame.torque_cmd = SanitizeFloat(torque_cmd);
      frame.torque_fb = SanitizeFloat(snap.torque);
      frame.pos_err_deg = SanitizeFloat(err_rad * kRadToDeg);
      frame.raw_rad = SanitizeFloat(snap.raw_angle);
      frame.zero_angle = SanitizeFloat(s_zero_angle);
      frame.dm_err_code = (float)snap.error_code;
      frame.temp_max = SanitizeFloat(max_temp);
      frame.mit_kd_val = SanitizeFloat(s_mit_kd);
      frame.rx_count = s_rx_count;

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
  board_init_fdcan2();
  board_init_uart5();
  board_init_uart7();
}

void BoardRtosInit(void)
{
  (void)osThreadNew(BringupYawTask, NULL, &s_task_attr);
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
