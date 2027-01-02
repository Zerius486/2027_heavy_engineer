/**
 * @file app_debug.c
 * @brief 面向 seria 工作台的双向调试遥测与在线调参协议实现
 */

#include "app_debug.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "alg_conversion.h"
#include "bsp_critical.h"
#include "bsp_stream.h"
#include "bsp_uart.h"

_Static_assert(sizeof(DebugTelemetryFrame) == 114U,
               "DebugTelemetryFrame size must be 114 bytes");
_Static_assert(sizeof(DebugRxCommand) == 10U,
               "DebugRxCommand size must be 10 bytes");

enum
{
  kDebugRxStreamCapacity = (uint16_t)(sizeof(DebugRxCommand) * 8U),
  kDebugRxQueueCapacity = 16U,
};

static UART_HandleTypeDef *s_debug_huart = NULL;
static AppRobotTuningConfig s_default_tuning;
static bool s_has_default_tuning = false;
static uint32_t s_tx_period_ms = kDebugDefaultTxPeriodMs;
static uint32_t s_last_tx_ms = 0U;
static bool s_has_tx = false;
static float s_excite_amp = 0.15f;
static int8_t s_yaw_step_sign = 1;
static int8_t s_pitch_step_sign = 1;

static uint8_t s_rx_stream_buf[kDebugRxStreamCapacity];
static StreamBuffer s_rx_stream;
static bool s_rx_stream_inited = false;

static DebugRxCommand s_rx_queue[kDebugRxQueueCapacity];
static uint8_t s_rx_queue_head = 0U;
static uint8_t s_rx_queue_tail = 0U;
static uint8_t s_rx_queue_count = 0U;

static DebugProtocolStats s_stats;

static float SanitizeFloat(float v)
{
  return isfinite(v) ? v : 0.0f;
}

static float SafeRatio(float ratio)
{
  return (isfinite(ratio) && fabsf(ratio) > 1.0e-6f) ? ratio : 1.0f;
}

static bool InRange(float v, float min_v, float max_v)
{
  return isfinite(v) && v >= min_v && v <= max_v;
}

static uint16_t ReadU16Le(const uint8_t *p)
{
  return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void WriteU16Le(uint8_t *p, uint16_t v)
{
  p[0] = (uint8_t)(v & 0xFFU);
  p[1] = (uint8_t)((v >> 8) & 0xFFU);
}

/**
 * @brief 计算标准 CRC16-Modbus（poly=0xA001, init=0xFFFF，与 seria checksum.rs 一致）
 */
uint16_t DebugCrc16Modbus(const uint8_t *data, uint16_t len)
{
  uint16_t crc = 0xFFFFU;
  if (data == NULL)
  {
    return crc;
  }
  for (uint16_t i = 0U; i < len; ++i)
  {
    crc ^= (uint16_t)data[i];
    for (uint8_t bit = 0U; bit < 8U; ++bit)
    {
      if ((crc & 0x0001U) != 0U)
      {
        crc = (uint16_t)((crc >> 1) ^ 0xA001U);
      }
      else
      {
        crc >>= 1;
      }
    }
  }
  return crc;
}

static void ResetRxState(void)
{
  StreamBufferInit(&s_rx_stream, s_rx_stream_buf, kDebugRxStreamCapacity);
  s_rx_stream_inited = true;
  s_rx_queue_head = 0U;
  s_rx_queue_tail = 0U;
  s_rx_queue_count = 0U;
}

static void EnqueueRxCommand(const DebugRxCommand *cmd)
{
  uint32_t primask = BspEnterCritical();
  if (s_rx_queue_count < kDebugRxQueueCapacity)
  {
    s_rx_queue[s_rx_queue_tail] = *cmd;
    s_rx_queue_tail = (uint8_t)((s_rx_queue_tail + 1U) % kDebugRxQueueCapacity);
    s_rx_queue_count++;
  }
  else
  {
    s_stats.rx_queue_overflow_count++;
  }
  BspExitCritical(primask);
}

static bool DequeueRxCommand(DebugRxCommand *out)
{
  uint32_t primask = BspEnterCritical();
  if (s_rx_queue_count == 0U)
  {
    BspExitCritical(primask);
    return false;
  }
  *out = s_rx_queue[s_rx_queue_head];
  s_rx_queue_head = (uint8_t)((s_rx_queue_head + 1U) % kDebugRxQueueCapacity);
  s_rx_queue_count--;
  BspExitCritical(primask);
  return true;
}

bool DebugProtocolInit(UART_HandleTypeDef *huart,
                       const AppRobotTuningConfig *default_tuning)
{
  uint32_t primask = BspEnterCritical();
  ResetRxState();
  memset(&s_stats, 0, sizeof(s_stats));
  s_tx_period_ms = kDebugDefaultTxPeriodMs;
  s_last_tx_ms = 0U;
  s_has_tx = false;
  s_excite_amp = 0.15f;
  s_yaw_step_sign = 1;
  s_pitch_step_sign = 1;
  if (default_tuning != NULL)
  {
    s_default_tuning = *default_tuning;
    s_has_default_tuning = true;
  }
  else
  {
    memset(&s_default_tuning, 0, sizeof(s_default_tuning));
    s_has_default_tuning = false;
  }
  s_debug_huart = NULL;
  BspExitCritical(primask);

  if (huart == NULL || UartIsRs485(huart))
  {
    return false;
  }

  s_debug_huart = huart;
  (void)UartSetBaudrate(huart, kDebugProtocolBaudrate);
  UartInit(huart, DebugProtocolRxCallback);
  return true;
}

void DebugProtocolRxCallback(uint8_t *rx_buffer, uint16_t rx_length)
{
  if (rx_buffer == NULL || rx_length == 0U)
  {
    return;
  }

  if (!s_rx_stream_inited)
  {
    ResetRxState();
  }

  StreamBufferAppend(&s_rx_stream, rx_buffer, rx_length);

  while (s_rx_stream.length >= sizeof(DebugRxCommand))
  {
    if (s_rx_stream.buffer[0] != kDebugFrameHead0 ||
        s_rx_stream.buffer[1] != kDebugFrameHead1)
    {
      StreamBufferConsume(&s_rx_stream, 1U);
      continue;
    }

    const uint16_t crc_offset = (uint16_t)(sizeof(DebugRxCommand) - 2U);
    uint16_t expected_crc = DebugCrc16Modbus(s_rx_stream.buffer, crc_offset);
    uint16_t actual_crc = ReadU16Le(&s_rx_stream.buffer[crc_offset]);
    if (expected_crc != actual_crc)
    {
      s_stats.rx_crc_error_count++;
      StreamBufferConsume(&s_rx_stream, 1U);
      continue;
    }

    DebugRxCommand cmd;
    memcpy(&cmd, s_rx_stream.buffer, sizeof(cmd));
    StreamBufferConsume(&s_rx_stream, (uint16_t)sizeof(cmd));
    s_stats.rx_frame_count++;
    EnqueueRxCommand(&cmd);
  }
}

static bool ApplySetParam(RobotSystem *sys, uint8_t param_id, float value)
{
  if (!isfinite(value))
  {
    return false;
  }

  bool ok = true;
  uint32_t primask = BspEnterCritical();

  switch ((DebugParamId)param_id)
  {
  case kDebugParamYawPosKp:
    if (!InRange(value, 0.0f, 60.0f))
    {
      ok = false;
      break;
    }
    sys->tuning.gimbal.yaw_pos_pid.kp = value;
    (void)PidSetGains(&sys->yaw_pos_pid, value, sys->yaw_pos_pid.ki,
                      sys->yaw_pos_pid.kd);
    break;

  case kDebugParamYawVelKp:
    if (!InRange(value, 0.0f, 10.0f))
    {
      ok = false;
      break;
    }
    sys->tuning.gimbal.yaw_vel_pid.kp = value;
    (void)PidSetGains(&sys->yaw_vel_pid, value, sys->yaw_vel_pid.ki,
                      sys->yaw_vel_pid.kd);
    break;

  case kDebugParamYawVelKi:
    if (!InRange(value, 0.0f, 30.0f))
    {
      ok = false;
      break;
    }
    sys->tuning.gimbal.yaw_vel_pid.ki = value;
    (void)PidSetGains(&sys->yaw_vel_pid, sys->yaw_vel_pid.kp, value,
                      sys->yaw_vel_pid.kd);
    break;

  case kDebugParamYawTdR:
    if (!InRange(value, 0.0f, 500.0f))
    {
      ok = false;
      break;
    }
    sys->tuning.gimbal.yaw_td_r = value;
    sys->yaw_td.r = value;
    if (value <= 0.0f)
    {
      sys->yaw_td.x1 = sys->yaw_target;
      sys->yaw_td.x2 = 0.0f;
      sys->yaw_td.fh = 0.0f;
    }
    break;

  case kDebugParamYawTdH:
    if (!InRange(value, 0.0f, 0.1f))
    {
      ok = false;
      break;
    }
    sys->tuning.gimbal.yaw_td_h = value;
    sys->yaw_td.h = value;
    if (value <= 0.0f)
    {
      sys->yaw_td.x1 = sys->yaw_target;
      sys->yaw_td.x2 = 0.0f;
      sys->yaw_td.fh = 0.0f;
    }
    break;

  case kDebugParamPitchPosKp:
    if (!InRange(value, 0.0f, 60.0f))
    {
      ok = false;
      break;
    }
    sys->tuning.gimbal.pitch_pos_pid.kp = value;
    (void)PidSetGains(&sys->pitch_pos_pid, value, sys->pitch_pos_pid.ki,
                      sys->pitch_pos_pid.kd);
    break;

  case kDebugParamPitchVelKp:
    if (!InRange(value, 0.0f, 10.0f))
    {
      ok = false;
      break;
    }
    sys->tuning.gimbal.pitch_vel_pid.kp = value;
    (void)PidSetGains(&sys->pitch_vel_pid, value, sys->pitch_vel_pid.ki,
                      sys->pitch_vel_pid.kd);
    break;

  case kDebugParamPitchVelKi:
    if (!InRange(value, 0.0f, 30.0f))
    {
      ok = false;
      break;
    }
    sys->tuning.gimbal.pitch_vel_pid.ki = value;
    (void)PidSetGains(&sys->pitch_vel_pid, sys->pitch_vel_pid.kp, value,
                      sys->pitch_vel_pid.kd);
    break;

  case kDebugParamPitchKgGravity:
    if (!InRange(value, 0.0f, 4.5f))
    {
      ok = false;
      break;
    }
    sys->tuning.gimbal.pitch_ff.kg_gravity = value;
    sys->pitch_ff.config.kg_gravity = value;
    sys->tuning.gimbal.pitch_gravity_comp.kg_gravity = value;
    break;

  case kDebugParamPitchGravityZero:
    if (!InRange(value, -1.57f, 1.57f))
    {
      ok = false;
      break;
    }
    sys->tuning.gimbal.pitch_ff.gravity_zero_angle = value;
    sys->pitch_ff.config.gravity_zero_angle = value;
    sys->tuning.gimbal.pitch_gravity_comp.com_phase_rad = value;
    break;

  case kDebugParamPitchKaAcc:
    if (!InRange(value, 0.0f, 0.20f))
    {
      ok = false;
      break;
    }
    sys->tuning.gimbal.pitch_ff.ka_acc = value;
    sys->pitch_ff.config.ka_acc = value;
    break;

  case kDebugParamPitchTdR:
    if (!InRange(value, 0.0f, 500.0f))
    {
      ok = false;
      break;
    }
    sys->tuning.gimbal.pitch_td_r = value;
    sys->pitch_td.r = value;
    if (value <= 0.0f)
    {
      sys->pitch_td.x1 = sys->pitch_target;
      sys->pitch_td.x2 = 0.0f;
      sys->pitch_td.fh = 0.0f;
    }
    break;

  case kDebugParamChassisOmega0:
    if (!InRange(value, 10.0f, 300.0f))
    {
      ok = false;
      break;
    }
    sys->tuning.chassis.wheel_ladrc.omega_0 = value;
    for (uint8_t i = 0U; i < (uint8_t)kAppWheelCount; ++i)
    {
      (void)DjiMotorSetLadrcBandwidth(
          &sys->chassis_motors[i], value,
          sys->tuning.chassis.wheel_ladrc.omega_c);
    }
    break;

  case kDebugParamChassisOmegaC:
    if (!InRange(value, 2.0f, 100.0f))
    {
      ok = false;
      break;
    }
    sys->tuning.chassis.wheel_ladrc.omega_c = value;
    for (uint8_t i = 0U; i < (uint8_t)kAppWheelCount; ++i)
    {
      (void)DjiMotorSetLadrcBandwidth(
          &sys->chassis_motors[i], sys->tuning.chassis.wheel_ladrc.omega_0,
          value);
    }
    break;

  case kDebugParamChassisB0:
    if (!InRange(value, 10.0f, 2000.0f))
    {
      ok = false;
      break;
    }
    sys->tuning.chassis.wheel_ladrc.b0 = value;
    for (uint8_t i = 0U; i < (uint8_t)kAppWheelCount; ++i)
    {
      (void)DjiMotorSetLadrcB0(&sys->chassis_motors[i], value);
    }
    break;

  case kDebugParamFollowKp:
    if (!InRange(value, 0.0f, 20.0f))
    {
      ok = false;
      break;
    }
    sys->tuning.chassis.follow_pid.kp = value;
    (void)PidSetGains(&sys->follow_pid, value, sys->follow_pid.ki,
                      sys->follow_pid.kd);
    break;

  case kDebugParamSpinOmega:
    if (!InRange(value, 0.0f, 12.0f))
    {
      ok = false;
      break;
    }
    sys->tuning.chassis.spin_omega = value;
    break;

  case kDebugParamFricOmega0:
    if (!InRange(value, 10.0f, 300.0f))
    {
      ok = false;
      break;
    }
    sys->tuning.shoot.friction_ladrc.omega_0 = value;
    for (uint8_t i = 0U; i < (uint8_t)kAppFrictionCount; ++i)
    {
      (void)DjiMotorSetLadrcBandwidth(
          &sys->friction_motors[i], value,
          sys->tuning.shoot.friction_ladrc.omega_c);
    }
    break;

  case kDebugParamFricOmegaC:
    if (!InRange(value, 2.0f, 100.0f))
    {
      ok = false;
      break;
    }
    sys->tuning.shoot.friction_ladrc.omega_c = value;
    for (uint8_t i = 0U; i < (uint8_t)kAppFrictionCount; ++i)
    {
      (void)DjiMotorSetLadrcBandwidth(
          &sys->friction_motors[i], sys->tuning.shoot.friction_ladrc.omega_0,
          value);
    }
    break;

  case kDebugParamFricB0:
    if (!InRange(value, 10.0f, 1000.0f))
    {
      ok = false;
      break;
    }
    sys->tuning.shoot.friction_ladrc.b0 = value;
    for (uint8_t i = 0U; i < (uint8_t)kAppFrictionCount; ++i)
    {
      (void)DjiMotorSetLadrcB0(&sys->friction_motors[i], value);
    }
    break;

  case kDebugParamTxPeriodMs:
    if (!InRange(value, (float)kDebugMinTxPeriodMs, (float)kDebugMaxTxPeriodMs))
    {
      ok = false;
      break;
    }
    s_tx_period_ms = (uint32_t)(value + 0.5f);
    break;

  case kDebugParamYawVelOmega0:
    if (!InRange(value, 10.0f, 300.0f))
    {
      ok = false;
      break;
    }
    sys->tuning.gimbal.yaw_vel_ladrc.omega_0 = value;
    (void)LadrcSetBandwidth(&sys->yaw_vel_ladrc, value,
                            sys->yaw_vel_ladrc.omega_c);
    break;

  case kDebugParamYawVelOmegaC:
    if (!InRange(value, 2.0f, 100.0f))
    {
      ok = false;
      break;
    }
    sys->tuning.gimbal.yaw_vel_ladrc.omega_c = value;
    (void)LadrcSetBandwidth(&sys->yaw_vel_ladrc, sys->yaw_vel_ladrc.omega_0,
                            value);
    break;

  case kDebugParamYawVelB0:
    if (!InRange(value, 2.0f, 200.0f))
    {
      ok = false;
      break;
    }
    sys->tuning.gimbal.yaw_vel_ladrc.b0 = value;
    (void)LadrcSetB0(&sys->yaw_vel_ladrc, value);
    break;

  case kDebugParamPitchVelOmega0:
    if (!InRange(value, 10.0f, 300.0f))
    {
      ok = false;
      break;
    }
    sys->tuning.gimbal.pitch_vel_ladrc.omega_0 = value;
    (void)LadrcSetBandwidth(&sys->pitch_vel_ladrc, value,
                            sys->pitch_vel_ladrc.omega_c);
    break;

  case kDebugParamPitchVelOmegaC:
    if (!InRange(value, 2.0f, 100.0f))
    {
      ok = false;
      break;
    }
    sys->tuning.gimbal.pitch_vel_ladrc.omega_c = value;
    (void)LadrcSetBandwidth(&sys->pitch_vel_ladrc, sys->pitch_vel_ladrc.omega_0,
                            value);
    break;

  case kDebugParamPitchVelB0:
    if (!InRange(value, 2.0f, 200.0f))
    {
      ok = false;
      break;
    }
    sys->tuning.gimbal.pitch_vel_ladrc.b0 = value;
    (void)LadrcSetB0(&sys->pitch_vel_ladrc, value);
    break;

  case kDebugParamExciteAmp:
    if (!InRange(value, 0.0f, 0.35f))
    {
      ok = false;
      break;
    }
    s_excite_amp = value;
    break;

  case kDebugParamYawMitKd:
    if (!InRange(value, 0.0f, 2.0f))
    {
      ok = false;
      break;
    }
    sys->tuning.gimbal.yaw_mit_kd = value;
    break;

  case kDebugParamYawTorqueMax:
    if (!InRange(value, 0.5f, 6.0f))
    {
      ok = false;
      break;
    }
    sys->tuning.gimbal.yaw_torque_max = value;
    sys->tuning.gimbal.yaw_vel_pid.output_max = value;
    sys->yaw_vel_pid.output_max = value;
    break;

  case kDebugParamChassisMaxSpeed:
    if (!InRange(value, 0.3f, 3.5f))
    {
      ok = false;
      break;
    }
    sys->chassis_cfg.max_speed = value;
    break;

  case kDebugParamChassisMaxOmega:
    if (!InRange(value, 0.5f, 8.0f))
    {
      ok = false;
      break;
    }
    sys->chassis_cfg.max_omega = value;
    break;

  case kDebugParamFollowKd:
    if (!InRange(value, 0.0f, 2.0f))
    {
      ok = false;
      break;
    }
    sys->tuning.chassis.follow_pid.kd = value;
    (void)PidSetGains(&sys->follow_pid, sys->follow_pid.kp, sys->follow_pid.ki,
                      value);
    break;

  default:
    ok = false;
    break;
  }

  BspExitCritical(primask);
  return ok;
}

static bool ApplyAction(RobotSystem *sys, uint8_t action_id)
{
  switch ((DebugActionId)action_id)
  {
  case kDebugActionEstop:
    PeripheralManagerEmergencyStopAll();
    return true;

  case kDebugActionClearEstop:
    PeripheralManagerClearEmergencyStop();
    return true;

  case kDebugActionClearFault:
  {
    uint32_t primask = BspEnterCritical();
    sys->clear_fault_seq++;
    BspExitCritical(primask);
    return true;
  }

  case kDebugActionResetTuning:
  {
    if (!s_has_default_tuning)
    {
      return false;
    }
    uint32_t primask = BspEnterCritical();
    const AppRobotTuningConfig *def = &s_default_tuning;

    sys->tuning.gimbal.yaw_pos_pid = def->gimbal.yaw_pos_pid;
    sys->tuning.gimbal.yaw_vel_pid = def->gimbal.yaw_vel_pid;
    sys->tuning.gimbal.yaw_vel_ladrc = def->gimbal.yaw_vel_ladrc;
    sys->tuning.gimbal.yaw_td_r = def->gimbal.yaw_td_r;
    sys->tuning.gimbal.yaw_td_h = def->gimbal.yaw_td_h;
    sys->tuning.gimbal.yaw_mit_kd = def->gimbal.yaw_mit_kd;
    sys->tuning.gimbal.yaw_torque_max = def->gimbal.yaw_torque_max;
    sys->yaw_vel_pid.output_max = def->gimbal.yaw_vel_pid.output_max;
    sys->chassis_cfg.max_speed = sys->default_chassis_cfg.max_speed;
    sys->chassis_cfg.max_omega = sys->default_chassis_cfg.max_omega;
    sys->tuning.gimbal.pitch_pos_pid = def->gimbal.pitch_pos_pid;
    sys->tuning.gimbal.pitch_vel_pid = def->gimbal.pitch_vel_pid;
    sys->tuning.gimbal.pitch_vel_ladrc = def->gimbal.pitch_vel_ladrc;
    sys->tuning.gimbal.pitch_ff = def->gimbal.pitch_ff;
    sys->tuning.gimbal.pitch_gravity_comp = def->gimbal.pitch_gravity_comp;
    sys->tuning.gimbal.pitch_td_r = def->gimbal.pitch_td_r;
    sys->tuning.gimbal.pitch_td_h = def->gimbal.pitch_td_h;
    sys->tuning.chassis.wheel_ladrc = def->chassis.wheel_ladrc;
    sys->tuning.chassis.follow_pid = def->chassis.follow_pid;
    sys->tuning.chassis.spin_omega = def->chassis.spin_omega;
    sys->tuning.shoot.friction_ladrc = def->shoot.friction_ladrc;

    (void)PidSetGains(&sys->yaw_pos_pid, def->gimbal.yaw_pos_pid.kp,
                      def->gimbal.yaw_pos_pid.ki, def->gimbal.yaw_pos_pid.kd);
    (void)PidSetGains(&sys->yaw_vel_pid, def->gimbal.yaw_vel_pid.kp,
                      def->gimbal.yaw_vel_pid.ki, def->gimbal.yaw_vel_pid.kd);
    (void)PidSetGains(&sys->pitch_pos_pid, def->gimbal.pitch_pos_pid.kp,
                      def->gimbal.pitch_pos_pid.ki,
                      def->gimbal.pitch_pos_pid.kd);
    (void)PidSetGains(&sys->pitch_vel_pid, def->gimbal.pitch_vel_pid.kp,
                      def->gimbal.pitch_vel_pid.ki,
                      def->gimbal.pitch_vel_pid.kd);
    if (def->gimbal.yaw_vel_ladrc.omega_0 > 0.0f &&
        def->gimbal.yaw_vel_ladrc.omega_c > 0.0f)
    {
      (void)LadrcSetBandwidth(&sys->yaw_vel_ladrc,
                              def->gimbal.yaw_vel_ladrc.omega_0,
                              def->gimbal.yaw_vel_ladrc.omega_c);
    }
    if (def->gimbal.yaw_vel_ladrc.b0 > 0.0f)
    {
      (void)LadrcSetB0(&sys->yaw_vel_ladrc, def->gimbal.yaw_vel_ladrc.b0);
    }
    if (def->gimbal.pitch_vel_ladrc.omega_0 > 0.0f &&
        def->gimbal.pitch_vel_ladrc.omega_c > 0.0f)
    {
      (void)LadrcSetBandwidth(&sys->pitch_vel_ladrc,
                              def->gimbal.pitch_vel_ladrc.omega_0,
                              def->gimbal.pitch_vel_ladrc.omega_c);
    }
    if (def->gimbal.pitch_vel_ladrc.b0 > 0.0f)
    {
      (void)LadrcSetB0(&sys->pitch_vel_ladrc, def->gimbal.pitch_vel_ladrc.b0);
    }
    sys->pitch_ff.config = def->gimbal.pitch_ff;

    sys->yaw_td.r =
        (isfinite(def->gimbal.yaw_td_r) && def->gimbal.yaw_td_r > 0.0f)
            ? def->gimbal.yaw_td_r
            : 0.0f;
    sys->yaw_td.h =
        (isfinite(def->gimbal.yaw_td_h) && def->gimbal.yaw_td_h > 0.0f)
            ? def->gimbal.yaw_td_h
            : 0.0f;
    if (sys->yaw_td.r <= 0.0f || sys->yaw_td.h <= 0.0f)
    {
      sys->yaw_td.x1 = sys->yaw_target;
      sys->yaw_td.x2 = 0.0f;
      sys->yaw_td.fh = 0.0f;
    }

    sys->pitch_td.r =
        (isfinite(def->gimbal.pitch_td_r) && def->gimbal.pitch_td_r > 0.0f)
            ? def->gimbal.pitch_td_r
            : 0.0f;
    sys->pitch_td.h =
        (isfinite(def->gimbal.pitch_td_h) && def->gimbal.pitch_td_h > 0.0f)
            ? def->gimbal.pitch_td_h
            : 0.0f;
    if (sys->pitch_td.r <= 0.0f || sys->pitch_td.h <= 0.0f)
    {
      sys->pitch_td.x1 = sys->pitch_target;
      sys->pitch_td.x2 = 0.0f;
      sys->pitch_td.fh = 0.0f;
    }

    for (uint8_t i = 0U; i < (uint8_t)kAppWheelCount; ++i)
    {
      (void)DjiMotorSetLadrcBandwidth(&sys->chassis_motors[i],
                                      def->chassis.wheel_ladrc.omega_0,
                                      def->chassis.wheel_ladrc.omega_c);
      (void)DjiMotorSetLadrcB0(&sys->chassis_motors[i],
                               def->chassis.wheel_ladrc.b0);
    }
    (void)PidSetGains(&sys->follow_pid, def->chassis.follow_pid.kp,
                      def->chassis.follow_pid.ki, def->chassis.follow_pid.kd);
    for (uint8_t i = 0U; i < (uint8_t)kAppFrictionCount; ++i)
    {
      (void)DjiMotorSetLadrcBandwidth(&sys->friction_motors[i],
                                      def->shoot.friction_ladrc.omega_0,
                                      def->shoot.friction_ladrc.omega_c);
      (void)DjiMotorSetLadrcB0(&sys->friction_motors[i],
                               def->shoot.friction_ladrc.b0);
    }

    s_tx_period_ms = kDebugDefaultTxPeriodMs;
    s_excite_amp = 0.15f;
    BspExitCritical(primask);
    return true;
  }

  case kDebugActionStepYaw:
  {
    if (!sys->gimbal_active || PeripheralManagerIsEmergencyStopped() ||
        s_excite_amp <= 0.0f)
    {
      return false;
    }
    uint32_t primask = BspEnterCritical();
    float next = sys->yaw_target + (float)s_yaw_step_sign * s_excite_amp;
    if (isfinite(sys->gimbal_cfg.yaw_min) &&
        isfinite(sys->gimbal_cfg.yaw_max) &&
        sys->gimbal_cfg.yaw_max > sys->gimbal_cfg.yaw_min)
    {
      if (sys->yaw_using_imu)
      {
        float base = sys->imu.chassis_yaw_continuous;
        next = MathClamp(next, base + sys->gimbal_cfg.yaw_min,
                         base + sys->gimbal_cfg.yaw_max);
      }
      else
      {
        next = MathClamp(next, sys->gimbal_cfg.yaw_min,
                         sys->gimbal_cfg.yaw_max);
      }
    }
    sys->yaw_target = next;
    s_yaw_step_sign = (int8_t)(-s_yaw_step_sign);
    BspExitCritical(primask);
    return true;
  }

  case kDebugActionStepPitch:
  {
    if (!sys->gimbal_active || PeripheralManagerIsEmergencyStopped() ||
        s_excite_amp <= 0.0f)
    {
      return false;
    }
    uint32_t primask = BspEnterCritical();
    float next = sys->pitch_target + (float)s_pitch_step_sign * s_excite_amp;
    if (sys->gimbal_cfg.pitch_max > sys->gimbal_cfg.pitch_min)
    {
      next = MathClamp(next, sys->gimbal_cfg.pitch_min,
                       sys->gimbal_cfg.pitch_max);
    }
    sys->pitch_target = next;
    s_pitch_step_sign = (int8_t)(-s_pitch_step_sign);
    BspExitCritical(primask);
    return true;
  }

  case kDebugActionCancelStep:
  {
    uint32_t primask = BspEnterCritical();
    DmMotorSnapshot ysnap = {0};
    DmMotorSnapshot psnap = {0};
    (void)DmMotorGetSnapshot(&sys->yaw_motor, &ysnap);
    (void)DmMotorGetSnapshot(&sys->pitch_motor, &psnap);
    float yratio = SafeRatio(sys->motor_map.gimbal_yaw.reduction_ratio);
    float pratio = SafeRatio(sys->motor_map.gimbal_pitch.reduction_ratio);
    float yaw_rel = (ysnap.angle - sys->motor_map.gimbal_yaw.zero_angle) / yratio;
    float pitch_rel =
        (psnap.angle - sys->motor_map.gimbal_pitch.zero_angle) / pratio;
    float yaw_fb =
        sys->yaw_using_imu ? (sys->imu.chassis_yaw_continuous + yaw_rel)
                           : yaw_rel;
    if (sys->gimbal_cfg.pitch_max > sys->gimbal_cfg.pitch_min)
    {
      pitch_rel = MathClamp(pitch_rel, sys->gimbal_cfg.pitch_min,
                            sys->gimbal_cfg.pitch_max);
    }
    sys->yaw_target = yaw_fb;
    sys->pitch_target = pitch_rel;
    sys->yaw_td.x1 = yaw_fb;
    sys->yaw_td.x2 = 0.0f;
    sys->yaw_td.fh = 0.0f;
    sys->pitch_td.x1 = pitch_rel;
    sys->pitch_td.x2 = 0.0f;
    sys->pitch_td.fh = 0.0f;
    BspExitCritical(primask);
    return true;
  }

  case kDebugActionSaveYawHwZero:
  {
    uint32_t primask = BspEnterCritical();
    bool can_zero =
        !sys->yaw_active &&
        (sys->yaw_motor.guard.state == kPeripheralStateDisabled);
    if (can_zero)
    {
      sys->yaw_save_hw_zero_req = true;
      sys->yaw_target = 0.0f;
      sys->yaw_td.x1 = 0.0f;
      sys->yaw_td.x2 = 0.0f;
      sys->yaw_td.fh = 0.0f;
    }
    BspExitCritical(primask);
    return can_zero;
  }

  default:
    return false;
  }
}

uint32_t DebugProtocolProcessRx(RobotSystem *sys)
{
  if (sys == NULL || !sys->initialized)
  {
    return 0U;
  }

  uint32_t applied = 0U;
  DebugRxCommand cmd;
  while (DequeueRxCommand(&cmd))
  {
    bool ok = false;
    if (cmd.cmd == (uint8_t)kDebugCmdSetParam)
    {
      ok = ApplySetParam(sys, cmd.param_id, cmd.value);
      if (ok)
      {
        s_stats.applied_param_count++;
      }
    }
    else if (cmd.cmd == (uint8_t)kDebugCmdAction)
    {
      ok = ApplyAction(sys, cmd.param_id);
      if (ok)
      {
        s_stats.applied_action_count++;
      }
    }

    if (ok)
    {
      applied++;
    }
    else
    {
      s_stats.rx_invalid_count++;
    }
  }
  return applied;
}

bool DebugProtocolBuildFrame(const RobotSystem *sys, const Bmi088Object *imu,
                             const Dt7Object *dt7,
                             const RefereeObject *referee, uint32_t now_ms,
                             DebugTelemetryFrame *out)
{
  if (sys == NULL || out == NULL)
  {
    return false;
  }

  RobotImuSnapshot imu_snap;
  bool chassis_power_on = false;
  bool gimbal_power_on = false;
  bool shoot_power_on = false;
  float power_budget = 0.0f;
  float chassis_est_power = 0.0f;
  float yaw_est_power = 0.0f;
  float dial_est_power = 0.0f;
  float fallback_buffer = 60.0f;
  float chassis_cur_sum = 0.0f;
  bool use_imu_yaw_comp = false;
  float warn_temp = 70.0f;

  uint32_t primask = BspEnterCritical();
  imu_snap = sys->imu;
  chassis_power_on = sys->chassis_power_on;
  gimbal_power_on = sys->gimbal_power_on;
  shoot_power_on = sys->shoot_power_on;
  power_budget = sys->last_power_budget_w;
  chassis_est_power = sys->last_chassis_est_power_w;
  yaw_est_power = sys->yaw_est_power_w;
  dial_est_power = sys->dial_est_power_w;
  fallback_buffer = sys->tuning.chassis.fallback_buffer_energy;
  for (uint8_t i = 0U; i < (uint8_t)kAppWheelCount; ++i)
  {
    chassis_cur_sum += fabsf(SanitizeFloat(sys->last_allocated_currents[i]));
  }
  use_imu_yaw_comp = sys->tuning.gimbal.use_imu_yaw_comp;
  float t1 = sys->tuning.chassis.motor_temp_warn_c;
  float t2 = sys->tuning.gimbal.dm_temp_warn_c;
  float t3 = sys->tuning.shoot.friction_temp_warn_c;
  float t4 = sys->tuning.shoot.dial_temp_warn_c;
  BspExitCritical(primask);

  if (t1 > 0.0f && t1 < warn_temp)
  {
    warn_temp = t1;
  }
  if (t2 > 0.0f && t2 < warn_temp)
  {
    warn_temp = t2;
  }
  if (t3 > 0.0f && t3 < warn_temp)
  {
    warn_temp = t3;
  }
  if (t4 > 0.0f && t4 < warn_temp)
  {
    warn_temp = t4;
  }

  float max_temp = 0.0f;
  uint16_t status = 0U;
  if (sys->gimbal_active || sys->chassis_active || sys->shoot_active)
  {
    status |= (uint16_t)kDebugStatusActive;
  }
  if (PeripheralManagerIsEmergencyStopped())
  {
    status |= (uint16_t)kDebugStatusEstop;
  }
  if (dt7 != NULL && PeripheralIsOnline(&dt7->guard))
  {
    status |= (uint16_t)kDebugStatusRcOk;
  }
  if (referee != NULL && PeripheralIsOnline(&referee->guard))
  {
    status |= (uint16_t)kDebugStatusRefOk;
  }
  if (imu_snap.valid)
  {
    status |= (uint16_t)kDebugStatusImuOk;
  }

  DmMotorSnapshot dm_snap = {0};
  DjiMotorSnapshot dji_snap = {0};

  // Yaw
  float yaw_ratio = SafeRatio(sys->motor_map.gimbal_yaw.reduction_ratio);
  (void)DmMotorGetSnapshot(&sys->yaw_motor, &dm_snap);
  float yaw_rel =
      (dm_snap.angle - sys->motor_map.gimbal_yaw.zero_angle) / yaw_ratio;
  float yaw_rel_omega = dm_snap.omega / yaw_ratio;
  if (dm_snap.guard_state == kPeripheralStateDisabled ||
      dm_snap.guard_state == kPeripheralStateEnabled)
  {
    status |= (uint16_t)kDebugStatusYawOk;
  }
  max_temp = fmaxf(max_temp, fmaxf(dm_snap.temperature_mos,
                                   dm_snap.temperature_rotor));

  // Pitch
  float pitch_ratio = SafeRatio(sys->motor_map.gimbal_pitch.reduction_ratio);
  memset(&dm_snap, 0, sizeof(dm_snap));
  (void)DmMotorGetSnapshot(&sys->pitch_motor, &dm_snap);
  float pitch_rel =
      (dm_snap.angle - sys->motor_map.gimbal_pitch.zero_angle) / pitch_ratio;
  float pitch_rel_omega = dm_snap.omega / pitch_ratio;
  if (dm_snap.guard_state == kPeripheralStateDisabled ||
      dm_snap.guard_state == kPeripheralStateEnabled)
  {
    status |= (uint16_t)kDebugStatusPitchOk;
  }
  max_temp = fmaxf(max_temp, fmaxf(dm_snap.temperature_mos,
                                   dm_snap.temperature_rotor));

  // Dial
  memset(&dm_snap, 0, sizeof(dm_snap));
  (void)DmMotorGetSnapshot(&sys->dial_motor, &dm_snap);
  if (dm_snap.guard_state == kPeripheralStateDisabled ||
      dm_snap.guard_state == kPeripheralStateEnabled)
  {
    status |= (uint16_t)kDebugStatusDialOk;
  }
  max_temp = fmaxf(max_temp, fmaxf(dm_snap.temperature_mos,
                                   dm_snap.temperature_rotor));

  // Chassis 4x M3508
  bool chassis_ok = true;
  for (uint8_t i = 0U; i < (uint8_t)kAppWheelCount; ++i)
  {
    memset(&dji_snap, 0, sizeof(dji_snap));
    (void)DjiMotorGetSnapshot(&sys->chassis_motors[i], &dji_snap);
    if (dji_snap.guard_state != kPeripheralStateDisabled &&
        dji_snap.guard_state != kPeripheralStateEnabled)
    {
      chassis_ok = false;
    }
    max_temp = fmaxf(max_temp, dji_snap.temperature);
  }
  if (chassis_ok)
  {
    status |= (uint16_t)kDebugStatusChassisOk;
  }

  // Friction 2x M3508
  bool fric_ok = true;
  float fric_omega[kAppFrictionCount] = {0.0f, 0.0f};
  for (uint8_t i = 0U; i < (uint8_t)kAppFrictionCount; ++i)
  {
    memset(&dji_snap, 0, sizeof(dji_snap));
    (void)DjiMotorGetSnapshot(&sys->friction_motors[i], &dji_snap);
    if (dji_snap.guard_state != kPeripheralStateDisabled &&
        dji_snap.guard_state != kPeripheralStateEnabled)
    {
      fric_ok = false;
    }
    fric_omega[i] =
        dji_snap.omega /
        SafeRatio(sys->motor_map.shoot_friction[i].reduction_ratio);
    max_temp = fmaxf(max_temp, dji_snap.temperature);
  }
  if (fric_ok)
  {
    status |= (uint16_t)kDebugStatusFricOk;
  }
  if (sys->friction_ready)
  {
    status |= (uint16_t)kDebugStatusFricRdy;
  }
  if (sys->dial_jam_locked || sys->dial_state == kRobotDialUnjamming)
  {
    status |= (uint16_t)kDebugStatusDialJam;
  }
  if (chassis_power_on)
  {
    status |= (uint16_t)kDebugStatusPwrChassis;
  }
  if (gimbal_power_on)
  {
    status |= (uint16_t)kDebugStatusPwrGimbal;
  }
  if (shoot_power_on)
  {
    status |= (uint16_t)kDebugStatusPwrShoot;
  }
  if (max_temp >= warn_temp)
  {
    status |= (uint16_t)kDebugStatusThermalWarn;
  }

  bool use_imu = use_imu_yaw_comp && imu_snap.valid;
  float yaw_ref = (sys->yaw_td.r > 0.0f && sys->yaw_td.h > 0.0f)
                      ? sys->yaw_td.x1
                      : sys->yaw_target;
  float yaw_fb =
      use_imu ? (imu_snap.chassis_yaw_continuous + yaw_rel) : yaw_rel;
  float yaw_omega =
      use_imu ? (imu_snap.chassis_yaw_rate + yaw_rel_omega) : yaw_rel_omega;

  float pitch_ref = (sys->pitch_td.r > 0.0f && sys->pitch_td.h > 0.0f)
                        ? sys->pitch_td.x1
                        : sys->pitch_target;

  float imu_temp = (imu != NULL) ? imu->temperature : 0.0f;
  float ref_buffer_j = fallback_buffer;
  if (referee != NULL && PeripheralIsOnline(&referee->guard))
  {
    RefereePowerHeatData pheat = {0};
    if (RefereeGetPowerHeat(referee, &pheat))
    {
      ref_buffer_j = (float)pheat.buffer_energy;
    }
  }

  memset(out, 0, sizeof(*out));
  out->head[0] = kDebugFrameHead0;
  out->head[1] = kDebugFrameHead1;
  out->t_ms = now_ms;
  out->status_bits = status;
  out->yaw_ref = SanitizeFloat(yaw_ref);
  out->yaw_fb = SanitizeFloat(yaw_fb);
  out->yaw_omega = SanitizeFloat(yaw_omega);
  out->yaw_torque = SanitizeFloat(sys->yaw_torque_cmd);
  out->pitch_ref = SanitizeFloat(pitch_ref);
  out->pitch_fb = SanitizeFloat(pitch_rel);
  out->pitch_omega = SanitizeFloat(pitch_rel_omega);
  out->pitch_torque = SanitizeFloat(sys->pitch_torque_cmd);
  out->imu_roll = SanitizeFloat(imu_snap.chassis_roll);
  out->imu_pitch = SanitizeFloat(imu_snap.chassis_pitch);
  out->imu_yaw = SanitizeFloat(imu_snap.chassis_yaw_continuous);
  out->imu_temp = SanitizeFloat(imu_temp);
  out->vx_cmd = SanitizeFloat(sys->kinetics.velocity.vx);
  out->vy_cmd = SanitizeFloat(sys->kinetics.velocity.vy);
  out->omega_cmd = SanitizeFloat(sys->kinetics.velocity.omega);
  out->power_budget = SanitizeFloat(power_budget);
  out->chassis_cur_sum = SanitizeFloat(chassis_cur_sum);
  out->fric_ref = SanitizeFloat(sys->friction_ramp.value);
  out->fric_l_omega = SanitizeFloat(fric_omega[kAppFrictionLeft]);
  out->fric_r_omega = SanitizeFloat(fric_omega[kAppFrictionRight]);
  out->dial_torque = SanitizeFloat(sys->dial_torque_cmd);
  out->max_temp = SanitizeFloat(max_temp);
  out->chassis_est_power = SanitizeFloat(chassis_est_power);
  out->yaw_est_power = SanitizeFloat(yaw_est_power);
  out->ref_buffer_j = SanitizeFloat(ref_buffer_j);
  out->dial_est_power = SanitizeFloat(dial_est_power);

  uint8_t *raw = (uint8_t *)out;
  const uint16_t crc_offset = (uint16_t)(sizeof(DebugTelemetryFrame) - 2U);
  uint16_t crc = DebugCrc16Modbus(raw, crc_offset);
  WriteU16Le(&raw[crc_offset], crc);
  return true;
}

bool DebugProtocolStepTx(const RobotSystem *sys, const Bmi088Object *imu,
                         const Dt7Object *dt7, const RefereeObject *referee,
                         uint32_t now_ms)
{
  if (sys == NULL || !sys->initialized || s_debug_huart == NULL)
  {
    return false;
  }

  uint32_t period_ms = s_tx_period_ms;
  if (period_ms < kDebugMinTxPeriodMs)
  {
    period_ms = kDebugMinTxPeriodMs;
  }
  if (s_has_tx && (uint32_t)(now_ms - s_last_tx_ms) < period_ms)
  {
    return false;
  }

  DebugTelemetryFrame frame;
  if (!DebugProtocolBuildFrame(sys, imu, dt7, referee, now_ms, &frame))
  {
    return false;
  }

  s_last_tx_ms = now_ms;
  s_has_tx = true;

  if (UartTransmitTry(s_debug_huart, (uint8_t *)&frame,
                      (uint16_t)sizeof(frame)))
  {
    s_stats.tx_frame_count++;
    return true;
  }
  s_stats.tx_drop_count++;
  return false;
}

uint32_t DebugProtocolGetTxPeriodMs(void)
{
  return s_tx_period_ms;
}

float DebugProtocolGetExciteAmp(void)
{
  return s_excite_amp;
}

void DebugProtocolGetStats(DebugProtocolStats *out)
{
  if (out == NULL)
  {
    return;
  }
  uint32_t primask = BspEnterCritical();
  *out = s_stats;
  BspExitCritical(primask);
}
