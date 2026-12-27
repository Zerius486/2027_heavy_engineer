/**
 * @file pitch_hold_demo.c
 * @brief Pitch 轴 DM4310 带安全护栏的零位保持台架 Demo（原生 seria Custom Struct 双向协议）
 * @note
 * - 仅初始化 FDCAN3（PD13 TX / PD12 RX）与 UART7（PE8 TX / PE7 RX @ 921600 bps）。
 * - 上电默认安全失能（0xFD），需在 seria 中手动点击「使能并缓升至零位」才会进入闭环。
 * - 内置 E-STOP 急停、软限位、超限/超速/过温/驱动故障/断线自动退失能锁存保护。
 */

#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "task.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "alg_conversion.h"
#include "alg_motion.h"
#include "alg_pid.h"
#include "board_config.h"
#include "bsp_critical.h"
#include "bsp_fdcan.h"
#include "bsp_stream.h"
#include "bsp_uart.h"
#include "dev_dm_motor.h"
#include "dev_peripheral.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// 与 caliper/src/app/app_config.c 中实测回填的 Pitch 标定值一致
static const float kPitchZeroAngle = 2.8688f;
static const float kPitchMinRad = -0.34f;
static const float kPitchMaxRad = 1.06f;
static const float kPitchTripMarginRad = 0.12f;
static const float kPitchRampRateRadS = 0.50f;
static const float kPitchMaxSafeOmega = 8.0f;
static const float kPitchMaxSafeTempC = 75.0f;
static const float kPitchTargetMinCmd = -0.32f;
static const float kPitchTargetMaxCmd = 1.02f;

enum
{
  kPitchTxId = 0x02U,
  kPitchRxId = 0x12U,
  kControlPeriodMs = 1U,       // 1 kHz 控制周期
  kTelemetryPeriodMs = 5U,     // 200 Hz 上行遥测
  kDisableKeepaliveMs = 20U,   // 失能态 50 Hz 探测查询
  kEnableRetryMs = 50U,        // 0xFC 使能重试节流
  kClearErrRetryMs = 100U,
  kFrameHead0 = 0xAAU,
  kFrameHead1 = 0x55U,
  kCmdSetParam = 0x01U,
  kCmdAction = 0x02U,
  kRxStreamCapacity = 80U,
  kCmdQueueCapacity = 16U,
};

// CH1 status_bits 状态位（对齐 docs/seria_pitch_hold.seria.json LED）
typedef enum
{
  kHoldStatusOnline = (1U << 0),
  kHoldStatusEnabled = (1U << 1),
  kHoldStatusEstop = (1U << 2),
  kHoldStatusTrip = (1U << 3),
  kHoldStatusDmFault = (1U << 4),
  kHoldStatusAtZero = (1U << 5),
  kHoldStatusTorqSat = (1U << 6),
  kHoldStatusRamping = (1U << 7),
} PitchHoldStatusBit;

// 下行参数 ID（cmd == 0x01）
typedef enum
{
  kHoldParamTargetRad = 0x01U,
  kHoldParamPosKp = 0x02U,
  kHoldParamVelKp = 0x03U,
  kHoldParamVelKi = 0x04U,
  kHoldParamKgGravity = 0x05U,
  kHoldParamTorqueMax = 0x06U,
} PitchHoldParamId;

// 下行动作 ID（cmd == 0x02）
typedef enum
{
  kHoldActionEstop = 0x01U,
  kHoldActionClearFault = 0x02U,
  kHoldActionEnableZero = 0x03U,
  kHoldActionEnableHold = 0x04U,
  kHoldActionDisable = 0x05U,
} PitchHoldActionId;

#pragma pack(push, 1)

// 上行遥测帧（总长 50 B：2B 帧头 + 46B 载荷 + 2B CRC16-Modbus LE）
typedef struct
{
  uint8_t head[2];      // {0xAA, 0x55}
  uint32_t t_ms;        // CH0: 毫秒时间戳 (ms)
  uint16_t status_bits; // CH1: 8 位状态位域
  float target_rad;     // CH2: 当前斜坡参考角 (rad)
  float pitch_rad;      // CH3: 当前相对零位角 (rad)
  float pitch_deg;      // CH4: 当前相对零位角 (deg)
  float omega;          // CH5: 电机轴角速度 (rad/s)
  float torque_cmd;     // CH6: 下发力矩指令 (Nm)
  float torque_fb;      // CH7: 电机反馈力矩 (Nm)
  float pos_err_deg;    // CH8: 位置跟踪误差 (deg)
  float kg_gravity;     // CH9: 当前重力前馈系数 (Nm)
  float temp_max;       // CH10: MOS/转子最高温度 (degC)
  uint32_t rx_count;    // CH11: 0x12 累计有效接收帧数
  uint16_t crc16;       // CRC16-Modbus LE（覆盖前 48 字节）
} PitchHoldTelemetryFrame;

// 下行控制/调参指令帧（总长 10 B）
typedef struct
{
  uint8_t head[2];  // {0xAA, 0x55}
  uint8_t cmd;      // kCmdSetParam / kCmdAction
  uint8_t param_id; // PitchHoldParamId / PitchHoldActionId
  float value;      // LE f32
  uint16_t crc16;   // CRC16-Modbus LE（覆盖前 8 字节）
} PitchHoldRxCommand;

#pragma pack(pop)

_Static_assert(sizeof(PitchHoldTelemetryFrame) == 50U,
               "PitchHoldTelemetryFrame must be 50 bytes");
_Static_assert(sizeof(PitchHoldRxCommand) == 10U,
               "PitchHoldRxCommand must be 10 bytes");

static DmMotor s_pitch_motor;
static volatile uint32_t s_rx_count = 0U;

static uint8_t s_rx_stream_buf[kRxStreamCapacity];
static StreamBuffer s_rx_stream;
static bool s_rx_stream_inited = false;

static PitchHoldRxCommand s_cmd_queue[kCmdQueueCapacity];
static uint8_t s_cmd_head = 0U;
static uint8_t s_cmd_tail = 0U;
static uint8_t s_cmd_count = 0U;

static PidObject s_pos_pid;
static PidObject s_vel_pid;
static MotionRamp s_ramp;

static bool s_enable_req = false;
static bool s_estop = false;
static bool s_safety_tripped = false;
static bool s_clear_err_req = false;
static bool s_was_closed_loop = false;
static bool s_has_enable_tx = false;
static bool s_has_disable_tx = false;
static bool s_has_clear_tx = false;
static bool s_has_telemetry_tx = false;
static uint32_t s_last_enable_ms = 0U;
static uint32_t s_last_disable_ms = 0U;
static uint32_t s_last_clear_ms = 0U;
static uint32_t s_last_telemetry_ms = 0U;

static float s_target_rad = 0.0f;
static float s_kg_gravity = 0.0f;
static float s_torque_max = 3.0f;

static const osThreadAttr_t s_demo_task_attr = {
    .name = "PitchHoldDemo",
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

static uint16_t ReadU16Le(const uint8_t *p)
{
  return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void WriteU16Le(uint8_t *p, uint16_t v)
{
  p[0] = (uint8_t)(v & 0xFFU);
  p[1] = (uint8_t)((v >> 8) & 0xFFU);
}

static uint16_t CalcCrc16Modbus(const uint8_t *data, uint16_t len)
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

static void EnqueueCmd(const PitchHoldRxCommand *cmd)
{
  uint32_t primask = BspEnterCritical();
  if (s_cmd_count < kCmdQueueCapacity)
  {
    s_cmd_queue[s_cmd_tail] = *cmd;
    s_cmd_tail = (uint8_t)((s_cmd_tail + 1U) % kCmdQueueCapacity);
    s_cmd_count++;
  }
  BspExitCritical(primask);
}

static bool DequeueCmd(PitchHoldRxCommand *out)
{
  uint32_t primask = BspEnterCritical();
  if (s_cmd_count == 0U)
  {
    BspExitCritical(primask);
    return false;
  }
  *out = s_cmd_queue[s_cmd_head];
  s_cmd_head = (uint8_t)((s_cmd_head + 1U) % kCmdQueueCapacity);
  s_cmd_count--;
  BspExitCritical(primask);
  return true;
}

static void PitchHoldFdcan3RxCallback(uint32_t std_id, uint8_t *rx_buffer)
{
  if (std_id != kPitchRxId || rx_buffer == NULL)
  {
    return;
  }
  DmMotorUpdate(&s_pitch_motor, rx_buffer);
  s_rx_count++;
}

static void PitchHoldUartRxCallback(uint8_t *rx_buffer, uint16_t rx_length)
{
  if (rx_buffer == NULL || rx_length == 0U)
  {
    return;
  }
  if (!s_rx_stream_inited)
  {
    StreamBufferInit(&s_rx_stream, s_rx_stream_buf, kRxStreamCapacity);
    s_rx_stream_inited = true;
  }

  StreamBufferAppend(&s_rx_stream, rx_buffer, rx_length);

  while (s_rx_stream.length >= sizeof(PitchHoldRxCommand))
  {
    if (s_rx_stream.buffer[0] != kFrameHead0 ||
        s_rx_stream.buffer[1] != kFrameHead1)
    {
      StreamBufferConsume(&s_rx_stream, 1U);
      continue;
    }

    const uint16_t crc_offset = (uint16_t)(sizeof(PitchHoldRxCommand) - 2U);
    uint16_t expected_crc = CalcCrc16Modbus(s_rx_stream.buffer, crc_offset);
    uint16_t actual_crc = ReadU16Le(&s_rx_stream.buffer[crc_offset]);
    if (expected_crc != actual_crc)
    {
      StreamBufferConsume(&s_rx_stream, 1U);
      continue;
    }

    PitchHoldRxCommand cmd;
    memcpy(&cmd, s_rx_stream.buffer, sizeof(cmd));
    StreamBufferConsume(&s_rx_stream, (uint16_t)sizeof(cmd));
    EnqueueCmd(&cmd);
  }
}

static void ForceDisableMotor(uint32_t now_ms, bool send_now)
{
  uint8_t tx_data[8];
  PidReset(&s_pos_pid);
  PidReset(&s_vel_pid);
  s_was_closed_loop = false;
  s_has_enable_tx = false;
  if (send_now || !s_has_disable_tx ||
      (uint32_t)(now_ms - s_last_disable_ms) >= kDisableKeepaliveMs)
  {
    s_last_disable_ms = now_ms;
    s_has_disable_tx = true;
    DmMotorPackDisable(&s_pitch_motor, tx_data);
    (void)FdcanTransmit(&hfdcan3, tx_data, 8U, kPitchTxId);
  }
}

static void ApplyCommand(const PitchHoldRxCommand *cmd, bool online,
                         float pitch_rel, uint32_t now_ms)
{
  if (cmd->cmd == kCmdSetParam)
  {
    switch ((PitchHoldParamId)cmd->param_id)
    {
    case kHoldParamTargetRad:
      if (InRange(cmd->value, kPitchTargetMinCmd, kPitchTargetMaxCmd))
      {
        s_target_rad = cmd->value;
      }
      break;
    case kHoldParamPosKp:
      if (InRange(cmd->value, 0.0f, 25.0f))
      {
        (void)PidSetGains(&s_pos_pid, cmd->value, s_pos_pid.ki, s_pos_pid.kd);
      }
      break;
    case kHoldParamVelKp:
      if (InRange(cmd->value, 0.0f, 3.0f))
      {
        (void)PidSetGains(&s_vel_pid, cmd->value, s_vel_pid.ki, s_vel_pid.kd);
      }
      break;
    case kHoldParamVelKi:
      if (InRange(cmd->value, 0.0f, 12.0f))
      {
        (void)PidSetGains(&s_vel_pid, s_vel_pid.kp, cmd->value, s_vel_pid.kd);
      }
      break;
    case kHoldParamKgGravity:
      if (InRange(cmd->value, 0.0f, 3.5f))
      {
        s_kg_gravity = cmd->value;
      }
      break;
    case kHoldParamTorqueMax:
      if (InRange(cmd->value, 0.5f, 6.0f))
      {
        s_torque_max = cmd->value;
        s_vel_pid.output_max = cmd->value;
        s_vel_pid.integral_max = cmd->value;
      }
      break;
    default:
      break;
    }
    return;
  }

  if (cmd->cmd == kCmdAction)
  {
    switch ((PitchHoldActionId)cmd->param_id)
    {
    case kHoldActionEstop:
      s_estop = true;
      s_enable_req = false;
      ForceDisableMotor(now_ms, true);
      break;
    case kHoldActionClearFault:
      s_estop = false;
      s_safety_tripped = false;
      s_clear_err_req = true;
      break;
    case kHoldActionEnableZero:
      if (!s_estop && !s_safety_tripped && online)
      {
        s_target_rad = 0.0f;
        s_enable_req = true;
      }
      break;
    case kHoldActionEnableHold:
      if (!s_estop && !s_safety_tripped && online && isfinite(pitch_rel))
      {
        s_target_rad =
            MathClamp(pitch_rel, kPitchTargetMinCmd, kPitchTargetMaxCmd);
        s_enable_req = true;
      }
      break;
    case kHoldActionDisable:
      s_enable_req = false;
      ForceDisableMotor(now_ms, true);
      break;
    default:
      break;
    }
  }
}

static void PitchHoldTask(void *argument)
{
  (void)argument;
  const float kDt = (float)kControlPeriodMs * 0.001f;
  const float kRadToDeg = 180.0f / (float)M_PI;

  StreamBufferInit(&s_rx_stream, s_rx_stream_buf, kRxStreamCapacity);
  s_rx_stream_inited = true;
  s_cmd_head = 0U;
  s_cmd_tail = 0U;
  s_cmd_count = 0U;

  PidConfig pos_cfg = {
      .kp = 6.0f,
      .ki = 0.0f,
      .kd = 0.0f,
      .sampling_time = kDt,
      .inv_dt = 1.0f / kDt,
      .is_derivativeonfeedback_enabled = true,
      .is_antiwindup_enabled = true,
      .output_max = 4.0f,
      .integral_max = 1.0f,
  };
  PidConfig vel_cfg = {
      .kp = 0.40f,
      .ki = 2.0f,
      .kd = 0.0f,
      .sampling_time = kDt,
      .inv_dt = 1.0f / kDt,
      .is_derivativeonfeedback_enabled = true,
      .is_antiwindup_enabled = true,
      .output_max = s_torque_max,
      .integral_max = s_torque_max,
  };
  PidInit(&s_pos_pid, &pos_cfg);
  PidInit(&s_vel_pid, &vel_cfg);
  s_ramp.value = 0.0f;

  PeripheralManagerInit();
  DmMotorInit(&s_pitch_motor, kDmMotorTypeJ4310, kDmMotorModeMit, kPitchTxId,
              kPitchRxId);
  DmMotorSetDirection(&s_pitch_motor, -1);
  (void)PeripheralManagerRegister(&s_pitch_motor.guard, false);

  FdcanInit(&hfdcan3, PitchHoldFdcan3RxCallback);
  UartInit(&huart7, PitchHoldUartRxCallback);

  for (;;)
  {
    uint32_t now_ms = HAL_GetTick();
    PeripheralManagerUpdateAll(now_ms);

    uint32_t rx_now = s_rx_count;
    DmMotorSnapshot snap = {0};
    (void)DmMotorGetSnapshot(&s_pitch_motor, &snap);
    bool online = PeripheralIsOnline(&s_pitch_motor.guard) &&
                  snap.angle_initialized && (rx_now > 0U);
    float pitch_rel = online ? (snap.angle - kPitchZeroAngle) : 0.0f;
    float temp_max =
        online ? fmaxf(snap.temperature_mos, snap.temperature_rotor) : 0.0f;
    bool dm_fault = (snap.guard_state == kPeripheralStateFault) ||
                    (online && snap.error_code >= 0x08U);

    PitchHoldRxCommand cmd;
    while (DequeueCmd(&cmd))
    {
      ApplyCommand(&cmd, online, pitch_rel, now_ms);
    }

    // 使能期间运行全量安全护栏，任意异常立即锁存退失能
    if (s_enable_req)
    {
      bool trip = false;
      if (!online || dm_fault || !isfinite(pitch_rel) || !isfinite(snap.omega))
      {
        trip = true;
      }
      else if (temp_max >= kPitchMaxSafeTempC)
      {
        trip = true;
      }
      else if (pitch_rel < (kPitchMinRad - kPitchTripMarginRad) ||
               pitch_rel > (kPitchMaxRad + kPitchTripMarginRad))
      {
        trip = true;
      }
      else if (fabsf(snap.omega) > kPitchMaxSafeOmega)
      {
        trip = true;
      }

      if (trip)
      {
        s_safety_tripped = true;
        s_enable_req = false;
        ForceDisableMotor(now_ms, true);
      }
    }

    float torque_cmd = 0.0f;
    bool torque_sat = false;
    bool ramping = false;
    uint8_t tx_data[8];

    if (snap.guard_state == kPeripheralStateFault)
    {
      PidReset(&s_pos_pid);
      PidReset(&s_vel_pid);
      s_was_closed_loop = false;
      s_has_enable_tx = false;
      if (s_clear_err_req &&
          (!s_has_clear_tx ||
           (uint32_t)(now_ms - s_last_clear_ms) >= kClearErrRetryMs))
      {
        s_clear_err_req = false;
        s_last_clear_ms = now_ms;
        s_has_clear_tx = true;
        DmMotorPackClearError(&s_pitch_motor, tx_data);
        (void)FdcanTransmit(&hfdcan3, tx_data, 8U, kPitchTxId);
      }
    }
    else if (!online)
    {
      s_clear_err_req = false;
      ForceDisableMotor(now_ms, false);
    }
    else if (!s_enable_req || s_estop || s_safety_tripped)
    {
      s_clear_err_req = false;
      ForceDisableMotor(now_ms, s_was_closed_loop);
    }
    else if (snap.guard_state == kPeripheralStateDisabled)
    {
      s_was_closed_loop = false;
      if (!s_has_enable_tx ||
          (uint32_t)(now_ms - s_last_enable_ms) >= kEnableRetryMs)
      {
        s_last_enable_ms = now_ms;
        s_has_enable_tx = true;
        DmMotorPackEnable(&s_pitch_motor, tx_data);
        (void)FdcanTransmit(&hfdcan3, tx_data, 8U, kPitchTxId);
      }
    }
    else if (snap.guard_state == kPeripheralStateEnabled)
    {
      if (!s_was_closed_loop)
      {
        // 首拍无扰锚定当前位置，再以 0.5 rad/s 缓升至目标角
        s_ramp.value = MathClamp(pitch_rel, kPitchMinRad, kPitchMaxRad);
        PidReset(&s_pos_pid);
        PidReset(&s_vel_pid);
        s_was_closed_loop = true;
      }

      float clamped_target =
          MathClamp(s_target_rad, kPitchMinRad, kPitchMaxRad);
      float pos_ref = MotionRampUpdate(&s_ramp, clamped_target,
                                       kPitchRampRateRadS, kPitchRampRateRadS,
                                       kDt);
      ramping = (fabsf(pos_ref - clamped_target) > 5.0e-3f);

      float vel_target = PidCalculate(&s_pos_pid, pos_ref, pitch_rel);
      float vel_out = PidCalculate(&s_vel_pid, vel_target, snap.omega);
      float grav_ff = s_kg_gravity * cosf(pitch_rel);
      float raw_tau = vel_out + grav_ff;
      torque_cmd = MathClamp(raw_tau, -s_torque_max, s_torque_max);
      if (torque_cmd != raw_tau)
      {
        torque_sat = true;
        if (s_vel_pid.is_antiwindup_enabled && s_vel_pid.inv_dt > 0.0f)
        {
          PidTrackOutput(&s_vel_pid, torque_cmd - raw_tau, s_vel_pid.inv_dt);
        }
      }

      s_pitch_motor.state.kp = 0.0f;
      s_pitch_motor.state.kd = 0.0f;
      DmMotorSetMitTarget(&s_pitch_motor, 0.0f, 0.0f, torque_cmd);
      DmMotorPackMit(&s_pitch_motor, tx_data);
      (void)FdcanTransmit(&hfdcan3, tx_data, 8U, kPitchTxId);
    }

    if (!s_has_telemetry_tx ||
        (uint32_t)(now_ms - s_last_telemetry_ms) >= kTelemetryPeriodMs)
    {
      s_last_telemetry_ms = now_ms;
      s_has_telemetry_tx = true;

      float pos_ref_out = s_was_closed_loop ? s_ramp.value : s_target_rad;
      float err_deg = online ? ((pos_ref_out - pitch_rel) * kRadToDeg) : 0.0f;

      uint16_t status = 0U;
      if (online)
      {
        status |= (uint16_t)kHoldStatusOnline;
      }
      if (s_was_closed_loop)
      {
        status |= (uint16_t)kHoldStatusEnabled;
      }
      if (s_estop)
      {
        status |= (uint16_t)kHoldStatusEstop;
      }
      if (s_safety_tripped)
      {
        status |= (uint16_t)kHoldStatusTrip;
      }
      if (dm_fault)
      {
        status |= (uint16_t)kHoldStatusDmFault;
      }
      if (s_was_closed_loop && fabsf(pitch_rel) <= 0.035f)
      {
        status |= (uint16_t)kHoldStatusAtZero;
      }
      if (torque_sat)
      {
        status |= (uint16_t)kHoldStatusTorqSat;
      }
      if (ramping)
      {
        status |= (uint16_t)kHoldStatusRamping;
      }

      PitchHoldTelemetryFrame frame;
      memset(&frame, 0, sizeof(frame));
      frame.head[0] = kFrameHead0;
      frame.head[1] = kFrameHead1;
      frame.t_ms = now_ms;
      frame.status_bits = status;
      frame.target_rad = SanitizeFloat(pos_ref_out);
      frame.pitch_rad = SanitizeFloat(pitch_rel);
      frame.pitch_deg = SanitizeFloat(pitch_rel * kRadToDeg);
      frame.omega = SanitizeFloat(online ? snap.omega : 0.0f);
      frame.torque_cmd = SanitizeFloat(torque_cmd);
      frame.torque_fb = SanitizeFloat(online ? snap.torque : 0.0f);
      frame.pos_err_deg = SanitizeFloat(err_deg);
      frame.kg_gravity = SanitizeFloat(s_kg_gravity);
      frame.temp_max = SanitizeFloat(temp_max);
      frame.rx_count = rx_now;

      uint8_t *raw = (uint8_t *)&frame;
      const uint16_t crc_offset =
          (uint16_t)(sizeof(PitchHoldTelemetryFrame) - 2U);
      WriteU16Le(&raw[crc_offset], CalcCrc16Modbus(raw, crc_offset));
      (void)UartTransmitTry(&huart7, raw, (uint16_t)sizeof(frame));
    }

    osDelay(kControlPeriodMs);
  }
}

void BoardRtosInit(void)
{
  (void)osThreadNew(PitchHoldTask, NULL, &s_demo_task_attr);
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
