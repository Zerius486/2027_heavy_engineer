/**
 * @file bringup_friction_demo.c
 * @brief 无 DT7、纯 seria 控速的双摩擦轮（M3508 直驱）1 阶 LADRC Bring-up Demo
 * @note
 * - 上电默认安全失能（0 A），支持左右单轮低速点动与双轮同步调速。
 * - 内置断线、过温、超速及双轮持续转速差失锁保护，触发后立即切 0 A 并锁存。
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
#include "app_seria_link.h"
#include "board_config.h"
#include "bsp_fdcan.h"
#include "dev_dji_motor.h"
#include "dev_peripheral.h"

#ifndef BRINGUP_FRIC_CAN_HANDLE
#define BRINGUP_FRIC_CAN_HANDLE hfdcan3
#endif
#ifndef BRINGUP_FRIC_UART_HANDLE
#define BRINGUP_FRIC_UART_HANDLE huart7
#endif
#ifndef BRINGUP_FRIC_BOARD_CAN_INIT
#define BRINGUP_FRIC_BOARD_CAN_INIT board_init_fdcan3
#endif
#ifndef BRINGUP_FRIC_BOARD_UART_INIT
#define BRINGUP_FRIC_BOARD_UART_INIT board_init_uart7
#endif
#ifndef BRINGUP_FRIC_BAUDRATE
#define BRINGUP_FRIC_BAUDRATE kSeriaDefaultBaudrate
#endif
#ifndef BRINGUP_FRIC_TX_ID
#define BRINGUP_FRIC_TX_ID 0x200U
#endif
#ifndef BRINGUP_FRIC_LEFT_RX_ID
#define BRINGUP_FRIC_LEFT_RX_ID 0x202U
#endif
#ifndef BRINGUP_FRIC_RIGHT_RX_ID
#define BRINGUP_FRIC_RIGHT_RX_ID 0x201U
#endif
#ifndef BRINGUP_FRIC_LEFT_DIR
#define BRINGUP_FRIC_LEFT_DIR 1
#endif
#ifndef BRINGUP_FRIC_RIGHT_DIR
#define BRINGUP_FRIC_RIGHT_DIR -1
#endif

static const float kFricJogOmegaRadS = 60.0f;
static const float kFricMaxSafeOmegaRadS = 950.0f;
static const float kFricMaxSafeTempC = 75.0f;
static const float kFricMismatchThreshRadS = 250.0f;
static const float kFricReadyTolRadS = 30.0f;
static const float kFricStopCutoffRadS = 2.0f;
static const float kFricMinFallRateRadS2 = 500.0f;

enum
{
  kControlPeriodMs = 1U,
  kTelemetryPeriodMs = 10U,
  kFricMismatchTripMs = 500U,
};

typedef enum
{
  kFricModeOff = 0,
  kFricModeDual = 1,
  kFricModeLeftJog = 2,
  kFricModeRightJog = 3,
} BringupFricRunMode;

typedef enum
{
  kFricStatusLeftOnline = (1U << 0),
  kFricStatusRightOnline = (1U << 1),
  kFricStatusEnabled = (1U << 2),
  kFricStatusEstop = (1U << 3),
  kFricStatusTrip = (1U << 4),
  kFricStatusReady = (1U << 5),
  kFricStatusCurSat = (1U << 6),
  kFricStatusRamping = (1U << 7),
} BringupFricStatusBit;

typedef enum
{
  kFricParamTargetOmega = 0x01U,
  kFricParamOmega0 = 0x02U,
  kFricParamOmegaC = 0x03U,
  kFricParamB0 = 0x04U,
  kFricParamCurrentMax = 0x05U,
  kFricParamRampRate = 0x06U,
} BringupFricParamId;

typedef enum
{
  kFricActionEstop = 0x01U,
  kFricActionClearFault = 0x02U,
  kFricActionDualLow = 0x03U,
  kFricActionDualTarget = 0x04U,
  kFricActionStop = 0x05U,
  kFricActionLeftJog = 0x06U,
  kFricActionRightJog = 0x07U,
} BringupFricActionId;

#pragma pack(push, 1)

// 54 B 上行帧：覆盖双轮转速、给定/反馈电流、温度与保护位域
typedef struct
{
  uint8_t head[2];      // {0xAA, 0x55}
  uint32_t t_ms;        // CH0: 毫秒时间戳 (ms)
  uint16_t status_bits; // CH1: BringupFricStatusBit
  float target_omega;   // CH2: 当前斜坡目标角速度 (rad/s)
  float fric_l_omega;   // CH3: 左轮反馈角速度 (rad/s)
  float fric_r_omega;   // CH4: 右轮反馈角速度 (rad/s)
  float omega_diff;     // CH5: 左右轮转速差 (rad/s)
  float cur_cmd_l;      // CH6: 左轮下发电流 (A)
  float cur_cmd_r;      // CH7: 右轮下发电流 (A)
  float cur_fb_l;       // CH8: 左轮反馈电流 (A)
  float cur_fb_r;       // CH9: 右轮反馈电流 (A)
  float temp_l;         // CH10: 左轮温度 (degC)
  float temp_r;         // CH11: 右轮温度 (degC)
  uint32_t rx_count;    // CH12: 累计 CAN 接收帧数
  uint16_t crc16;       // CRC16-Modbus LE
} BringupFrictionTelemetryFrame;

#pragma pack(pop)

_Static_assert(sizeof(BringupFrictionTelemetryFrame) == 54U,
               "BringupFrictionTelemetryFrame must be 54 bytes");

static DjiMotor s_fric_left;
static DjiMotor s_fric_right;
static SeriaLink s_link;
static volatile uint32_t s_rx_count = 0U;

static MotionRamp s_ramp;
static float s_prev_ramp_omega = 0.0f;

static BringupFricRunMode s_mode = kFricModeOff;
static bool s_stopping = false;
static bool s_estop = false;
static bool s_safety_tripped = false;
static uint32_t s_mismatch_ms = 0U;
static bool s_has_telemetry_tx = false;
static uint32_t s_last_telemetry_ms = 0U;

static float s_target_omega = 100.0f;
static float s_omega_0 = 80.0f;
static float s_omega_c = 20.0f;
static float s_b0 = 530.0f;
static float s_current_max = 6.0f;
static float s_ramp_rate = 300.0f;

static const osThreadAttr_t s_task_attr = {
    .name = "BringupFric",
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

static void FricCanRxCallback(uint32_t std_id, uint8_t *rx_buffer)
{
  if (rx_buffer == NULL)
  {
    return;
  }
  if (std_id == BRINGUP_FRIC_LEFT_RX_ID)
  {
    DjiMotorUpdate(&s_fric_left, rx_buffer);
    s_rx_count++;
  }
  else if (std_id == BRINGUP_FRIC_RIGHT_RX_ID)
  {
    DjiMotorUpdate(&s_fric_right, rx_buffer);
    s_rx_count++;
  }
}

static void FricUartRxCallback(uint8_t *rx_buffer, uint16_t rx_length)
{
  SeriaLinkFeedBytes(&s_link, rx_buffer, rx_length);
}

static void ForceStopAll(void)
{
  s_mode = kFricModeOff;
  s_stopping = false;
  s_ramp.value = 0.0f;
  s_prev_ramp_omega = 0.0f;
  s_mismatch_ms = 0U;
  DjiMotorDisable(&s_fric_left);
  DjiMotorDisable(&s_fric_right);
  DjiMotorSetLadrcFeedforward(&s_fric_left, 0.0f, 0.0f, 0.0f);
  DjiMotorSetLadrcFeedforward(&s_fric_right, 0.0f, 0.0f, 0.0f);
}

static void ApplyCommand(const SeriaRxCommand *cmd, bool left_online,
                         bool right_online)
{
  if (cmd->cmd == (uint8_t)kSeriaCmdSetParam)
  {
    switch ((BringupFricParamId)cmd->param_id)
    {
    case kFricParamTargetOmega:
      if (InRange(cmd->value, 0.0f, 800.0f))
      {
        s_target_omega = cmd->value;
      }
      break;
    case kFricParamOmega0:
      if (InRange(cmd->value, 10.0f, 300.0f))
      {
        s_omega_0 = cmd->value;
        (void)DjiMotorSetLadrcBandwidth(&s_fric_left, s_omega_0, s_omega_c);
        (void)DjiMotorSetLadrcBandwidth(&s_fric_right, s_omega_0, s_omega_c);
      }
      break;
    case kFricParamOmegaC:
      if (InRange(cmd->value, 2.0f, 100.0f))
      {
        s_omega_c = cmd->value;
        (void)DjiMotorSetLadrcBandwidth(&s_fric_left, s_omega_0, s_omega_c);
        (void)DjiMotorSetLadrcBandwidth(&s_fric_right, s_omega_0, s_omega_c);
      }
      break;
    case kFricParamB0:
      if (InRange(cmd->value, 10.0f, 1000.0f))
      {
        s_b0 = cmd->value;
        (void)DjiMotorSetLadrcB0(&s_fric_left, s_b0);
        (void)DjiMotorSetLadrcB0(&s_fric_right, s_b0);
      }
      break;
    case kFricParamCurrentMax:
      if (InRange(cmd->value, 1.0f, 12.0f))
      {
        s_current_max = cmd->value;
      }
      break;
    case kFricParamRampRate:
      if (InRange(cmd->value, 50.0f, 1200.0f))
      {
        s_ramp_rate = cmd->value;
      }
      break;
    default:
      break;
    }
    return;
  }

  if (cmd->cmd == (uint8_t)kSeriaCmdAction)
  {
    switch ((BringupFricActionId)cmd->param_id)
    {
    case kFricActionEstop:
      s_estop = true;
      ForceStopAll();
      break;
    case kFricActionClearFault:
      s_estop = false;
      s_safety_tripped = false;
      s_mismatch_ms = 0U;
      ForceStopAll();
      break;
    case kFricActionDualLow:
      if (!s_estop && !s_safety_tripped && left_online && right_online)
      {
        s_target_omega = 100.0f;
        s_stopping = false;
        s_mismatch_ms = 0U;
        if (s_mode != kFricModeDual)
        {
          s_ramp.value = 0.0f;
          s_prev_ramp_omega = 0.0f;
        }
        s_mode = kFricModeDual;
      }
      break;
    case kFricActionDualTarget:
      if (!s_estop && !s_safety_tripped && left_online && right_online)
      {
        s_stopping = false;
        s_mismatch_ms = 0U;
        if (s_mode != kFricModeDual)
        {
          s_ramp.value = 0.0f;
          s_prev_ramp_omega = 0.0f;
        }
        s_mode = kFricModeDual;
      }
      break;
    case kFricActionStop:
      if (s_mode != kFricModeOff)
      {
        s_stopping = true;
      }
      break;
    case kFricActionLeftJog:
      if (!s_estop && !s_safety_tripped && left_online)
      {
        s_stopping = false;
        s_mismatch_ms = 0U;
        s_ramp.value = 0.0f;
        s_prev_ramp_omega = 0.0f;
        DjiMotorDisable(&s_fric_right);
        DjiMotorSetLadrcFeedforward(&s_fric_right, 0.0f, 0.0f, 0.0f);
        s_mode = kFricModeLeftJog;
      }
      break;
    case kFricActionRightJog:
      if (!s_estop && !s_safety_tripped && right_online)
      {
        s_stopping = false;
        s_mismatch_ms = 0U;
        s_ramp.value = 0.0f;
        s_prev_ramp_omega = 0.0f;
        DjiMotorDisable(&s_fric_left);
        DjiMotorSetLadrcFeedforward(&s_fric_left, 0.0f, 0.0f, 0.0f);
        s_mode = kFricModeRightJog;
      }
      break;
    default:
      break;
    }
  }
}

static bool StepSingleWheel(DjiMotor *motor, const DjiMotorSnapshot *snap,
                            float target_omega, float ref_accel,
                            float current_max, float *cmd_out)
{
  if (snap->guard_state != kPeripheralStateEnabled)
  {
    (void)DjiMotorEnable(motor);
  }
  DjiMotorSetLadrcFeedforward(motor, 0.0f, ref_accel, 0.0f);
  motor->state.given_omega = target_omega;
  DjiMotorCurrentCalculateWithFeedback(motor, snap->continuous_angle,
                                       snap->omega);
  float raw_i = motor->state.given_current;
  float clamped_i = MathClamp(raw_i, -current_max, current_max);
  motor->state.given_current = clamped_i;
  DjiMotorTrackOutput(motor, clamped_i);
  if (cmd_out != NULL)
  {
    *cmd_out = clamped_i;
  }
  return (clamped_i != raw_i);
}

static void BringupFrictionTask(void *argument)
{
  (void)argument;
  const float kDt = (float)kControlPeriodMs * 0.001f;

  DjiMotorLadrcConfig ladrc_cfg = {
      .omega_0 = s_omega_0,
      .omega_c = s_omega_c,
      .b0 = s_b0,
      .period_ms = kControlPeriodMs,
  };

  PeripheralManagerInit();
  (void)DjiMotorInitLadrc(&s_fric_left, kDjiMotorM3508, kDjiMotorModeSpeed,
                          &ladrc_cfg);
  s_fric_left.state.id = BRINGUP_FRIC_LEFT_RX_ID;
  DjiMotorSetDirection(&s_fric_left, BRINGUP_FRIC_LEFT_DIR);
  (void)PeripheralManagerRegister(&s_fric_left.guard, false);

  (void)DjiMotorInitLadrc(&s_fric_right, kDjiMotorM3508, kDjiMotorModeSpeed,
                          &ladrc_cfg);
  s_fric_right.state.id = BRINGUP_FRIC_RIGHT_RX_ID;
  DjiMotorSetDirection(&s_fric_right, BRINGUP_FRIC_RIGHT_DIR);
  (void)PeripheralManagerRegister(&s_fric_right.guard, false);

  s_ramp.value = 0.0f;

  FdcanInit(&BRINGUP_FRIC_CAN_HANDLE, FricCanRxCallback);
  (void)SeriaLinkInit(&s_link, &BRINGUP_FRIC_UART_HANDLE, BRINGUP_FRIC_BAUDRATE,
                      FricUartRxCallback);

  for (;;)
  {
    uint32_t now_ms = HAL_GetTick();
    PeripheralManagerUpdateAll(now_ms);

    uint32_t rx_now = s_rx_count;
    DjiMotorSnapshot snap_l = {0};
    DjiMotorSnapshot snap_r = {0};
    (void)DjiMotorGetSnapshot(&s_fric_left, &snap_l);
    (void)DjiMotorGetSnapshot(&s_fric_right, &snap_r);

    bool left_online = PeripheralIsOnline(&s_fric_left.guard);
    bool right_online = PeripheralIsOnline(&s_fric_right.guard);
    float omega_l = left_online ? SanitizeFloat(snap_l.omega) : 0.0f;
    float omega_r = right_online ? SanitizeFloat(snap_r.omega) : 0.0f;
    float temp_l = left_online ? SanitizeFloat(snap_l.temperature) : 0.0f;
    float temp_r = right_online ? SanitizeFloat(snap_r.temperature) : 0.0f;

    SeriaRxCommand cmd;
    while (SeriaLinkPollCommand(&s_link, &cmd))
    {
      ApplyCommand(&cmd, left_online, right_online);
    }

    // 安全护栏：必需电机掉线 / 过温 / 超速 / 双轮持续转速差失锁
    if (s_mode != kFricModeOff)
    {
      bool missing_req =
          ((s_mode == kFricModeDual) && (!left_online || !right_online)) ||
          ((s_mode == kFricModeLeftJog) && !left_online) ||
          ((s_mode == kFricModeRightJog) && !right_online);
      bool over_temp =
          (temp_l >= kFricMaxSafeTempC) || (temp_r >= kFricMaxSafeTempC);
      bool over_speed = (fabsf(omega_l) > kFricMaxSafeOmegaRadS) ||
                        (fabsf(omega_r) > kFricMaxSafeOmegaRadS);

      bool mismatch_trip = false;
      if (s_mode == kFricModeDual && !s_stopping)
      {
        if (fabsf(omega_l - omega_r) > kFricMismatchThreshRadS)
        {
          s_mismatch_ms += kControlPeriodMs;
          if (s_mismatch_ms >= kFricMismatchTripMs)
          {
            mismatch_trip = true;
          }
        }
        else
        {
          s_mismatch_ms = 0U;
        }
      }
      else
      {
        s_mismatch_ms = 0U;
      }

      if (missing_req || over_temp || over_speed || mismatch_trip || s_estop)
      {
        if (!s_estop)
        {
          s_safety_tripped = true;
        }
        ForceStopAll();
      }
    }
    else
    {
      s_mismatch_ms = 0U;
    }

    float cur_cmd_l = 0.0f;
    float cur_cmd_r = 0.0f;
    float ref_omega = 0.0f;
    bool cur_sat = false;
    bool ramping = false;
    bool ready = false;

    if (s_mode != kFricModeOff && !s_estop && !s_safety_tripped)
    {
      float goal = 0.0f;
      if (!s_stopping)
      {
        goal = (s_mode == kFricModeDual) ? s_target_omega : kFricJogOmegaRadS;
      }
      float fall_rate = fmaxf(kFricMinFallRateRadS2, s_ramp_rate);
      ref_omega =
          MotionRampUpdate(&s_ramp, goal, s_ramp_rate, fall_rate, kDt);
      float ref_accel = (ref_omega - s_prev_ramp_omega) / kDt;
      s_prev_ramp_omega = ref_omega;

      if (s_stopping && ref_omega <= kFricStopCutoffRadS)
      {
        ForceStopAll();
        ref_omega = 0.0f;
      }
      else
      {
        ramping = (fabsf(ref_omega - goal) > 5.0f);
        if (s_mode == kFricModeDual)
        {
          bool sat_l = StepSingleWheel(&s_fric_left, &snap_l, ref_omega,
                                       ref_accel, s_current_max, &cur_cmd_l);
          bool sat_r = StepSingleWheel(&s_fric_right, &snap_r, ref_omega,
                                       ref_accel, s_current_max, &cur_cmd_r);
          cur_sat = sat_l || sat_r;
          ready = !s_stopping && goal > 10.0f &&
                  (fabsf(omega_l - goal) <= kFricReadyTolRadS) &&
                  (fabsf(omega_r - goal) <= kFricReadyTolRadS);
        }
        else if (s_mode == kFricModeLeftJog)
        {
          DjiMotorDisable(&s_fric_right);
          cur_sat = StepSingleWheel(&s_fric_left, &snap_l, ref_omega, ref_accel,
                                    s_current_max, &cur_cmd_l);
          ready = !s_stopping && (fabsf(omega_l - goal) <= kFricReadyTolRadS);
        }
        else if (s_mode == kFricModeRightJog)
        {
          DjiMotorDisable(&s_fric_left);
          cur_sat = StepSingleWheel(&s_fric_right, &snap_r, ref_omega,
                                    ref_accel, s_current_max, &cur_cmd_r);
          ready = !s_stopping && (fabsf(omega_r - goal) <= kFricReadyTolRadS);
        }
      }
    }
    else
    {
      DjiMotorDisable(&s_fric_left);
      DjiMotorDisable(&s_fric_right);
      s_ramp.value = 0.0f;
      s_prev_ramp_omega = 0.0f;
    }

    DjiMotor *group[2] = {&s_fric_left, &s_fric_right};
    uint8_t tx_data[8] = {0};
    DjiMotorPackCurrentGroup(group, 2U, BRINGUP_FRIC_TX_ID, tx_data);
    (void)FdcanTransmit(&BRINGUP_FRIC_CAN_HANDLE, tx_data, 8U,
                        BRINGUP_FRIC_TX_ID);

    if (!s_has_telemetry_tx ||
        (uint32_t)(now_ms - s_last_telemetry_ms) >= kTelemetryPeriodMs)
    {
      s_last_telemetry_ms = now_ms;
      s_has_telemetry_tx = true;

      uint16_t status = 0U;
      if (left_online)
      {
        status |= (uint16_t)kFricStatusLeftOnline;
      }
      if (right_online)
      {
        status |= (uint16_t)kFricStatusRightOnline;
      }
      if (s_mode != kFricModeOff)
      {
        status |= (uint16_t)kFricStatusEnabled;
      }
      if (s_estop)
      {
        status |= (uint16_t)kFricStatusEstop;
      }
      if (s_safety_tripped)
      {
        status |= (uint16_t)kFricStatusTrip;
      }
      if (ready)
      {
        status |= (uint16_t)kFricStatusReady;
      }
      if (cur_sat)
      {
        status |= (uint16_t)kFricStatusCurSat;
      }
      if (ramping)
      {
        status |= (uint16_t)kFricStatusRamping;
      }

      BringupFrictionTelemetryFrame frame;
      memset(&frame, 0, sizeof(frame));
      frame.t_ms = now_ms;
      frame.status_bits = status;
      frame.target_omega = SanitizeFloat(ref_omega);
      frame.fric_l_omega = omega_l;
      frame.fric_r_omega = omega_r;
      frame.omega_diff = SanitizeFloat(omega_l - omega_r);
      frame.cur_cmd_l = SanitizeFloat(cur_cmd_l);
      frame.cur_cmd_r = SanitizeFloat(cur_cmd_r);
      frame.cur_fb_l = left_online ? SanitizeFloat(snap_l.current) : 0.0f;
      frame.cur_fb_r = right_online ? SanitizeFloat(snap_r.current) : 0.0f;
      frame.temp_l = temp_l;
      frame.temp_r = temp_r;
      frame.rx_count = rx_now;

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
  BRINGUP_FRIC_BOARD_CAN_INIT();
  BRINGUP_FRIC_BOARD_UART_INIT();
}

void BoardRtosInit(void)
{
  (void)osThreadNew(BringupFrictionTask, NULL, &s_task_attr);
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
