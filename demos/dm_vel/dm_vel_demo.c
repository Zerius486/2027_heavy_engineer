/**
 * @file dm_vel_demo.c
 * @brief DM4310 匀速转动台架测试 Demo（原生 seria Custom Struct 双向协议）
 * @note
 * - 仅初始化 FDCAN3（PD13 TX / PD12 RX）与 UART7（PE8 TX / PE7 RX @ 921600 bps）。
 * - 上电默认安全失能（0xFD），需在 seria 中手动点击正转/反转才会进入闭环。
 * - 无机械角度限位，支持连续多圈转动；内置 E-STOP 急停、超速/过温/驱动故障/断线自动退失能锁存保护。
 * - 遥测透传 DM4310 原始 error_code 与 TRQ_SAT 饱和标志，便于排查电机或供电问题。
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

static const float kTargetVelMin = -12.0f;
static const float kTargetVelMax = 12.0f;
static const float kVelRampRateRadS2 = 4.0f;
static const float kMaxSafeOmega = 20.0f;
static const float kMaxSafeTempC = 75.0f;
static const float kTorqueMaxMin = 0.2f;
static const float kTorqueMaxMax = 5.0f;
static const float kVelPidOutputMax = 10.0f;
static const float kVelPidIntegralMax = 4.0f;
static const float kAtVelToleranceRadS = 0.15f;
static const float kRampingToleranceRadS = 0.02f;

enum
{
  kMotorTxId = 0x02U,
  kMotorRxId = 0x12U,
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

// CH1 status_bits 状态位（对齐 docs/seria_dm_vel.seria.json LED）
typedef enum
{
  kVelStatusOnline = (1U << 0),
  kVelStatusEnabled = (1U << 1),
  kVelStatusEstop = (1U << 2),
  kVelStatusTrip = (1U << 3),
  kVelStatusDmFault = (1U << 4),
  kVelStatusAtVel = (1U << 5),
  kVelStatusTorqSat = (1U << 6),
  kVelStatusRamping = (1U << 7),
} DmVelStatusBit;

// 下行参数 ID（cmd == 0x01）
typedef enum
{
  kVelParamTargetVel = 0x01U,
  kVelParamVelKp = 0x02U,
  kVelParamVelKi = 0x03U,
  kVelParamTauFf = 0x04U,
  kVelParamTorqueMax = 0x05U,
} DmVelParamId;

// 下行动作 ID（cmd == 0x02）
typedef enum
{
  kVelActionEstop = 0x01U,
  kVelActionClearFault = 0x02U,
  kVelActionEnablePos = 0x03U,
  kVelActionEnableNeg = 0x04U,
  kVelActionRampStop = 0x05U,
  kVelActionDisable = 0x06U,
} DmVelActionId;

#pragma pack(push, 1)

// 上行遥测帧（总长 50 B：2B 帧头 + 46B 载荷 + 2B CRC16-Modbus LE）
typedef struct
{
  uint8_t head[2];      // {0xAA, 0x55}
  uint32_t t_ms;        // CH0: 毫秒时间戳 (ms)
  uint16_t status_bits; // CH1: 8 位状态位域
  float vel_ref;        // CH2: 当前斜坡目标角速度 (rad/s)
  float omega;          // CH3: 电机轴反馈角速度 (rad/s)
  float vel_err;        // CH4: 角速度跟踪误差 (rad/s)
  float angle_rad;      // CH5: 连续反馈角度 (rad)
  float torque_cmd;     // CH6: 下发力矩指令 (Nm)
  float torque_fb;      // CH7: 电机反馈力矩 (Nm)
  float dm_err_code;    // CH8: DM4310 原始 error_code (0..15)
  float tau_ff;         // CH9: 当前前馈力矩 (Nm)
  float temp_max;       // CH10: MOS/转子最高温度 (degC)
  uint32_t rx_count;    // CH11: 0x12 累计有效接收帧数
  uint16_t crc16;       // CRC16-Modbus LE（覆盖前 48 字节）
} DmVelTelemetryFrame;

// 下行控制/调参指令帧（总长 10 B）
typedef struct
{
  uint8_t head[2];  // {0xAA, 0x55}
  uint8_t cmd;      // kCmdSetParam / kCmdAction
  uint8_t param_id; // DmVelParamId / DmVelActionId
  float value;      // LE f32
  uint16_t crc16;   // CRC16-Modbus LE（覆盖前 8 字节）
} DmVelRxCommand;

#pragma pack(pop)

_Static_assert(sizeof(DmVelTelemetryFrame) == 50U,
               "DmVelTelemetryFrame must be 50 bytes");
_Static_assert(sizeof(DmVelRxCommand) == 10U,
               "DmVelRxCommand must be 10 bytes");

static DmMotor s_motor;
static volatile uint32_t s_rx_count = 0U;

static uint8_t s_rx_stream_buf[kRxStreamCapacity];
static StreamBuffer s_rx_stream;
static bool s_rx_stream_inited = false;

static DmVelRxCommand s_cmd_queue[kCmdQueueCapacity];
static uint8_t s_cmd_head = 0U;
static uint8_t s_cmd_tail = 0U;
static uint8_t s_cmd_count = 0U;

static PidObject s_vel_pid;
static MotionRamp s_vel_ramp;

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

static float s_target_vel = 2.0f;
static float s_tau_ff = 0.0f;
static float s_torque_max = 2.0f;

static const osThreadAttr_t s_demo_task_attr = {
    .name = "DmVelDemo",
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

static void EnqueueCmd(const DmVelRxCommand *cmd)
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

static bool DequeueCmd(DmVelRxCommand *out)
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

static void DmVelFdcan3RxCallback(uint32_t std_id, uint8_t *rx_buffer)
{
  if (std_id != kMotorRxId || rx_buffer == NULL)
  {
    return;
  }
  DmMotorUpdate(&s_motor, rx_buffer);
  s_rx_count++;
}

static void DmVelUartRxCallback(uint8_t *rx_buffer, uint16_t rx_length)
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

  while (s_rx_stream.length >= sizeof(DmVelRxCommand))
  {
    if (s_rx_stream.buffer[0] != kFrameHead0 ||
        s_rx_stream.buffer[1] != kFrameHead1)
    {
      StreamBufferConsume(&s_rx_stream, 1U);
      continue;
    }

    const uint16_t crc_offset = (uint16_t)(sizeof(DmVelRxCommand) - 2U);
    uint16_t expected_crc = CalcCrc16Modbus(s_rx_stream.buffer, crc_offset);
    uint16_t actual_crc = ReadU16Le(&s_rx_stream.buffer[crc_offset]);
    if (expected_crc != actual_crc)
    {
      StreamBufferConsume(&s_rx_stream, 1U);
      continue;
    }

    DmVelRxCommand cmd;
    memcpy(&cmd, s_rx_stream.buffer, sizeof(cmd));
    StreamBufferConsume(&s_rx_stream, (uint16_t)sizeof(cmd));
    EnqueueCmd(&cmd);
  }
}

static void ForceDisableMotor(uint32_t now_ms, bool send_now)
{
  uint8_t tx_data[8];
  PidReset(&s_vel_pid);
  s_was_closed_loop = false;
  s_has_enable_tx = false;
  if (send_now || !s_has_disable_tx ||
      (uint32_t)(now_ms - s_last_disable_ms) >= kDisableKeepaliveMs)
  {
    s_last_disable_ms = now_ms;
    s_has_disable_tx = true;
    DmMotorPackDisable(&s_motor, tx_data);
    (void)FdcanTransmit(&hfdcan3, tx_data, 8U, kMotorTxId);
  }
}

static void ApplyCommand(const DmVelRxCommand *cmd, bool online,
                         uint32_t now_ms)
{
  if (cmd->cmd == kCmdSetParam)
  {
    switch ((DmVelParamId)cmd->param_id)
    {
    case kVelParamTargetVel:
      if (InRange(cmd->value, kTargetVelMin, kTargetVelMax))
      {
        s_target_vel = cmd->value;
      }
      break;
    case kVelParamVelKp:
      if (InRange(cmd->value, 0.0f, 2.0f))
      {
        (void)PidSetGains(&s_vel_pid, cmd->value, s_vel_pid.ki, s_vel_pid.kd);
      }
      break;
    case kVelParamVelKi:
      if (InRange(cmd->value, 0.0f, 15.0f))
      {
        (void)PidSetGains(&s_vel_pid, s_vel_pid.kp, cmd->value, s_vel_pid.kd);
      }
      break;
    case kVelParamTauFf:
      if (InRange(cmd->value, -3.0f, 3.0f))
      {
        s_tau_ff = cmd->value;
      }
      break;
    case kVelParamTorqueMax:
      if (InRange(cmd->value, kTorqueMaxMin, kTorqueMaxMax))
      {
        s_torque_max = cmd->value;
      }
      break;
    default:
      break;
    }
    return;
  }

  if (cmd->cmd == kCmdAction)
  {
    switch ((DmVelActionId)cmd->param_id)
    {
    case kVelActionEstop:
      s_estop = true;
      s_enable_req = false;
      ForceDisableMotor(now_ms, true);
      break;
    case kVelActionClearFault:
      s_estop = false;
      s_safety_tripped = false;
      s_clear_err_req = true;
      break;
    case kVelActionEnablePos:
      if (!s_estop && !s_safety_tripped && online)
      {
        s_target_vel = 2.0f;
        s_enable_req = true;
      }
      break;
    case kVelActionEnableNeg:
      if (!s_estop && !s_safety_tripped && online)
      {
        s_target_vel = -2.0f;
        s_enable_req = true;
      }
      break;
    case kVelActionRampStop:
      s_target_vel = 0.0f;
      break;
    case kVelActionDisable:
      s_enable_req = false;
      ForceDisableMotor(now_ms, true);
      break;
    default:
      break;
    }
  }
}

static void DmVelTask(void *argument)
{
  (void)argument;
  const float kDt = (float)kControlPeriodMs * 0.001f;

  StreamBufferInit(&s_rx_stream, s_rx_stream_buf, kRxStreamCapacity);
  s_rx_stream_inited = true;
  s_cmd_head = 0U;
  s_cmd_tail = 0U;
  s_cmd_count = 0U;

  // output_max 刻意高于 s_torque_max，使外部限幅能够准确触发 TRQ_SAT 状态位
  PidConfig vel_cfg = {
      .kp = 0.20f,
      .ki = 1.50f,
      .kd = 0.0f,
      .sampling_time = kDt,
      .inv_dt = 1.0f / kDt,
      .is_derivativeonfeedback_enabled = true,
      .is_antiwindup_enabled = true,
      .output_max = kVelPidOutputMax,
      .integral_max = kVelPidIntegralMax,
  };
  PidInit(&s_vel_pid, &vel_cfg);
  s_vel_ramp.value = 0.0f;

  PeripheralManagerInit();
  DmMotorInit(&s_motor, kDmMotorTypeJ4310, kDmMotorModeMit, kMotorTxId,
              kMotorRxId);
  DmMotorSetDirection(&s_motor, 1);
  (void)PeripheralManagerRegister(&s_motor.guard, false);

  FdcanInit(&hfdcan3, DmVelFdcan3RxCallback);
  UartInit(&huart7, DmVelUartRxCallback);

  for (;;)
  {
    uint32_t now_ms = HAL_GetTick();
    PeripheralManagerUpdateAll(now_ms);

    uint32_t rx_now = s_rx_count;
    DmMotorSnapshot snap = {0};
    (void)DmMotorGetSnapshot(&s_motor, &snap);
    bool online = PeripheralIsOnline(&s_motor.guard) &&
                  snap.angle_initialized && (rx_now > 0U);
    float temp_max =
        online ? fmaxf(snap.temperature_mos, snap.temperature_rotor) : 0.0f;
    bool dm_fault = (snap.guard_state == kPeripheralStateFault) ||
                    (online && snap.error_code >= 0x08U);

    DmVelRxCommand cmd;
    while (DequeueCmd(&cmd))
    {
      ApplyCommand(&cmd, online, now_ms);
    }

    // 使能期间运行安全护栏（无角度限位），任意异常立即锁存退失能
    if (s_enable_req)
    {
      bool trip = false;
      if (!online || dm_fault || !isfinite(snap.omega))
      {
        trip = true;
      }
      else if (temp_max >= kMaxSafeTempC)
      {
        trip = true;
      }
      else if (fabsf(snap.omega) > kMaxSafeOmega)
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
        DmMotorPackClearError(&s_motor, tx_data);
        (void)FdcanTransmit(&hfdcan3, tx_data, 8U, kMotorTxId);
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
        DmMotorPackEnable(&s_motor, tx_data);
        (void)FdcanTransmit(&hfdcan3, tx_data, 8U, kMotorTxId);
      }
    }
    else if (snap.guard_state == kPeripheralStateEnabled)
    {
      if (!s_was_closed_loop)
      {
        // 首拍无扰锚定当前角速度，再按 4 rad/s^2 斜坡趋近目标转速
        s_vel_ramp.value = MathClamp(snap.omega, kTargetVelMin, kTargetVelMax);
        PidReset(&s_vel_pid);
        s_was_closed_loop = true;
      }

      float clamped_target =
          MathClamp(s_target_vel, kTargetVelMin, kTargetVelMax);
      float vel_ref = MotionRampUpdate(&s_vel_ramp, clamped_target,
                                       kVelRampRateRadS2, kVelRampRateRadS2,
                                       kDt);
      ramping = (fabsf(vel_ref - clamped_target) > kRampingToleranceRadS);

      float vel_out = PidCalculate(&s_vel_pid, vel_ref, snap.omega);
      float raw_tau = vel_out + s_tau_ff;
      torque_cmd = MathClamp(raw_tau, -s_torque_max, s_torque_max);
      if (torque_cmd != raw_tau)
      {
        torque_sat = true;
        if (s_vel_pid.is_antiwindup_enabled && s_vel_pid.inv_dt > 0.0f)
        {
          PidTrackOutput(&s_vel_pid, torque_cmd - raw_tau, s_vel_pid.inv_dt);
        }
      }

      s_motor.state.kp = 0.0f;
      s_motor.state.kd = 0.0f;
      DmMotorSetMitTarget(&s_motor, 0.0f, 0.0f, torque_cmd);
      DmMotorPackMit(&s_motor, tx_data);
      (void)FdcanTransmit(&hfdcan3, tx_data, 8U, kMotorTxId);
    }

    if (!s_has_telemetry_tx ||
        (uint32_t)(now_ms - s_last_telemetry_ms) >= kTelemetryPeriodMs)
    {
      s_last_telemetry_ms = now_ms;
      s_has_telemetry_tx = true;

      float vel_ref_out = s_was_closed_loop ? s_vel_ramp.value : s_target_vel;
      float omega_out = online ? snap.omega : 0.0f;
      float vel_err = online ? (vel_ref_out - omega_out) : 0.0f;

      uint16_t status = 0U;
      if (online)
      {
        status |= (uint16_t)kVelStatusOnline;
      }
      if (s_was_closed_loop)
      {
        status |= (uint16_t)kVelStatusEnabled;
      }
      if (s_estop)
      {
        status |= (uint16_t)kVelStatusEstop;
      }
      if (s_safety_tripped)
      {
        status |= (uint16_t)kVelStatusTrip;
      }
      if (dm_fault)
      {
        status |= (uint16_t)kVelStatusDmFault;
      }
      if (s_was_closed_loop &&
          fabsf(vel_ref_out - omega_out) <= kAtVelToleranceRadS)
      {
        status |= (uint16_t)kVelStatusAtVel;
      }
      if (torque_sat)
      {
        status |= (uint16_t)kVelStatusTorqSat;
      }
      if (ramping)
      {
        status |= (uint16_t)kVelStatusRamping;
      }

      DmVelTelemetryFrame frame;
      memset(&frame, 0, sizeof(frame));
      frame.head[0] = kFrameHead0;
      frame.head[1] = kFrameHead1;
      frame.t_ms = now_ms;
      frame.status_bits = status;
      frame.vel_ref = SanitizeFloat(vel_ref_out);
      frame.omega = SanitizeFloat(omega_out);
      frame.vel_err = SanitizeFloat(vel_err);
      frame.angle_rad = SanitizeFloat(online ? snap.angle : 0.0f);
      frame.torque_cmd = SanitizeFloat(torque_cmd);
      frame.torque_fb = SanitizeFloat(online ? snap.torque : 0.0f);
      frame.dm_err_code = online ? (float)snap.error_code : 0.0f;
      frame.tau_ff = SanitizeFloat(s_tau_ff);
      frame.temp_max = SanitizeFloat(temp_max);
      frame.rx_count = rx_now;

      uint8_t *raw = (uint8_t *)&frame;
      const uint16_t crc_offset =
          (uint16_t)(sizeof(DmVelTelemetryFrame) - 2U);
      WriteU16Le(&raw[crc_offset], CalcCrc16Modbus(raw, crc_offset));
      (void)UartTransmitTry(&huart7, raw, (uint16_t)sizeof(frame));
    }

    osDelay(kControlPeriodMs);
  }
}

void BoardRtosInit(void)
{
  (void)osThreadNew(DmVelTask, NULL, &s_demo_task_attr);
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
