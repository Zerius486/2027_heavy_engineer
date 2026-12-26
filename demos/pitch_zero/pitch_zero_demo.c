/**
 * @file pitch_zero_demo.c
 * @brief Pitch 轴 DM4310 零位角与机械限位测算 Demo（原生 seria Custom Struct 双向协议）
 * @note
 * - 仅初始化 FDCAN3（PD13 TX / PD12 RX）与 UART7（PE8 TX / PE7 RX @ 921600 bps）。
 * - 绝不发送 0xFC 使能帧、MIT 力矩帧或 0xFE 写零点指令，仅以 50 Hz 发送 0xFD 失能查询帧。
 * - 上行采用 seria Custom Struct（AA 55 + 12 路小端通道 + CRC16-Modbus LE，50 B @ 50 Hz）；
 *   下行采用 10 B HEX 指令（AA 55 + cmd + action_id + f32_le + CRC16-Modbus LE）。
 */

#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "task.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "alg_conversion.h"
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

enum
{
  kPitchTxId = 0x02U,
  kPitchRxId = 0x12U,
  kDemoLoopPeriodMs = 20U,      // 50 Hz 查询与遥测
  kDemoZeroSampleTarget = 25U,  // 零位均值采样帧数（约 0.5 s）
  kDemoFrameHead0 = 0xAAU,
  kDemoFrameHead1 = 0x55U,
  kDemoCmdAction = 0x02U,
  kDemoRxStreamCapacity = 80U,
  kDemoActionQueueCapacity = 8U,
};

// CH1 status_bits 状态位（对齐 docs/seria_pitch_zero.seria.json LED）
typedef enum
{
  kDemoStatusOnline = (1U << 0),    // 电机在线且已收到首帧角度
  kDemoStatusZeroSet = (1U << 1),   // 已完成 25 帧水平零位采样
  kDemoStatusSampling = (1U << 2),  // 正在采零位均值
  kDemoStatusSweepOk = (1U << 3),   // 已记录相对扫掠极值
  kDemoStatusDirInv = (1U << 4),    // 预览方向取反（1 => direction = -1.0f）
  kDemoStatusDmErr = (1U << 5),     // DM4310 上报错误码 (>= 2)
  kDemoStatusLinkLost = (1U << 6),  // 曾在线后掉线
  kDemoStatusDisOnly = (1U << 7),   // 恒为 1：纯 0xFD 失能只读模式
} PitchZeroStatusBit;

// 下行动作 ID（cmd == 0x02）
typedef enum
{
  kDemoActionSampleZero = 0x01U, // 采水平零位（25 帧均值）
  kDemoActionResetSweep = 0x02U, // 重置相对扫掠极值
  kDemoActionToggleDir = 0x03U,  // 切换 direction 预览符号 (+1 / -1)
  kDemoActionClearZero = 0x04U,  // 清除已采零位
} PitchZeroActionId;

#pragma pack(push, 1)

// 上行遥测帧（总长 50 B：2B 帧头 + 46B 载荷 + 2B CRC16-Modbus LE）
typedef struct
{
  uint8_t head[2];      // 固定为 {0xAA, 0x55}
  uint32_t t_ms;        // CH0: 毫秒时间戳 (ms)
  uint16_t status_bits; // CH1: 8 位状态位域
  float raw_rad;        // CH2: DM4310 原始协议角 (rad)
  float raw_deg;        // CH3: DM4310 原始协议角 (deg)
  float zero_angle;     // CH4: 折算后 app_config zero_angle (rad)
  float rel_rad;        // CH5: 折算后相对零位角 (rad)
  float rel_deg;        // CH6: 折算后相对零位角 (deg)
  float pitch_min;      // CH7: 折算后扫掠下限 (rad)
  float pitch_max;      // CH8: 折算后扫掠上限 (rad)
  float omega;          // CH9: 电机轴角速度 (rad/s)
  float temp_max;       // CH10: MOS/转子最高温度 (degC)
  uint32_t rx_count;    // CH11: 0x12 累计有效接收帧数
  uint16_t crc16;       // CRC16-Modbus LE（覆盖前 48 字节）
} PitchZeroTelemetryFrame;

// 下行指令帧（总长 10 B：与 app_debug.h 完全一致）
typedef struct
{
  uint8_t head[2];  // 固定为 {0xAA, 0x55}
  uint8_t cmd;      // 固定为 0x02 (kDemoCmdAction)
  uint8_t param_id; // PitchZeroActionId
  float value;      // 预留（忽略）
  uint16_t crc16;   // CRC16-Modbus LE（覆盖前 8 字节）
} PitchZeroRxCommand;

#pragma pack(pop)

_Static_assert(sizeof(PitchZeroTelemetryFrame) == 50U,
               "PitchZeroTelemetryFrame must be 50 bytes");
_Static_assert(sizeof(PitchZeroRxCommand) == 10U,
               "PitchZeroRxCommand must be 10 bytes");

static DmMotor s_pitch_motor;
static volatile uint32_t s_rx_count = 0U;

static uint8_t s_rx_stream_buf[kDemoRxStreamCapacity];
static StreamBuffer s_rx_stream;
static bool s_rx_stream_inited = false;

static uint8_t s_action_queue[kDemoActionQueueCapacity];
static uint8_t s_action_head = 0U;
static uint8_t s_action_tail = 0U;
static uint8_t s_action_count = 0U;

static uint32_t s_last_rx_seen = 0U;
static bool s_ever_online = false;
static bool s_dir_inverted = false;

static bool s_zero_set = false;
static float s_zero_raw_rad = 0.0f;
static bool s_zero_sampling = false;
static uint32_t s_zero_sample_count = 0U;
static double s_zero_sample_sum = 0.0;

static bool s_sweep_inited = false;
static float s_raw_rel_min = 0.0f;
static float s_raw_rel_max = 0.0f;

static const osThreadAttr_t s_demo_task_attr = {
    .name = "PitchZeroDemo",
    .stack_size = 1024 * 4,
    .priority = (osPriority_t)osPriorityNormal,
};

static float SanitizeFloat(float v)
{
  return isfinite(v) ? v : 0.0f;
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

static void EnqueueAction(uint8_t action_id)
{
  uint32_t primask = BspEnterCritical();
  if (s_action_count < kDemoActionQueueCapacity)
  {
    s_action_queue[s_action_tail] = action_id;
    s_action_tail = (uint8_t)((s_action_tail + 1U) % kDemoActionQueueCapacity);
    s_action_count++;
  }
  BspExitCritical(primask);
}

static bool DequeueAction(uint8_t *out)
{
  uint32_t primask = BspEnterCritical();
  if (s_action_count == 0U)
  {
    BspExitCritical(primask);
    return false;
  }
  *out = s_action_queue[s_action_head];
  s_action_head = (uint8_t)((s_action_head + 1U) % kDemoActionQueueCapacity);
  s_action_count--;
  BspExitCritical(primask);
  return true;
}

static void PitchZeroFdcan3RxCallback(uint32_t std_id, uint8_t *rx_buffer)
{
  if (std_id != kPitchRxId || rx_buffer == NULL)
  {
    return;
  }
  DmMotorUpdate(&s_pitch_motor, rx_buffer);
  s_rx_count++;
}

static void PitchZeroUartRxCallback(uint8_t *rx_buffer, uint16_t rx_length)
{
  if (rx_buffer == NULL || rx_length == 0U)
  {
    return;
  }
  if (!s_rx_stream_inited)
  {
    StreamBufferInit(&s_rx_stream, s_rx_stream_buf, kDemoRxStreamCapacity);
    s_rx_stream_inited = true;
  }

  StreamBufferAppend(&s_rx_stream, rx_buffer, rx_length);

  while (s_rx_stream.length >= sizeof(PitchZeroRxCommand))
  {
    if (s_rx_stream.buffer[0] != kDemoFrameHead0 ||
        s_rx_stream.buffer[1] != kDemoFrameHead1)
    {
      StreamBufferConsume(&s_rx_stream, 1U);
      continue;
    }

    const uint16_t crc_offset = (uint16_t)(sizeof(PitchZeroRxCommand) - 2U);
    uint16_t expected_crc = CalcCrc16Modbus(s_rx_stream.buffer, crc_offset);
    uint16_t actual_crc = ReadU16Le(&s_rx_stream.buffer[crc_offset]);
    if (expected_crc != actual_crc)
    {
      StreamBufferConsume(&s_rx_stream, 1U);
      continue;
    }

    PitchZeroRxCommand cmd;
    memcpy(&cmd, s_rx_stream.buffer, sizeof(cmd));
    StreamBufferConsume(&s_rx_stream, (uint16_t)sizeof(cmd));
    if (cmd.cmd == kDemoCmdAction)
    {
      EnqueueAction(cmd.param_id);
    }
  }
}

static void PitchZeroTask(void *argument)
{
  (void)argument;
  const float kRadToDeg = 180.0f / (float)M_PI;
  uint8_t tx_data[8];

  StreamBufferInit(&s_rx_stream, s_rx_stream_buf, kDemoRxStreamCapacity);
  s_rx_stream_inited = true;
  s_action_head = 0U;
  s_action_tail = 0U;
  s_action_count = 0U;

  PeripheralManagerInit();
  DmMotorInit(&s_pitch_motor, kDmMotorTypeJ4310, kDmMotorModeMit, kPitchTxId,
              kPitchRxId);
  DmMotorSetDirection(&s_pitch_motor, 1);
  (void)PeripheralManagerRegister(&s_pitch_motor.guard, false);

  FdcanInit(&hfdcan3, PitchZeroFdcan3RxCallback);
  UartInit(&huart7, PitchZeroUartRxCallback);

  for (;;)
  {
    uint32_t now_ms = HAL_GetTick();
    PeripheralManagerUpdateAll(now_ms);

    // 仅发送 0xFD 失能查询帧：保持完全卸力、零控制输出、不写 Flash
    DmMotorPackDisable(&s_pitch_motor, tx_data);
    (void)FdcanTransmit(&hfdcan3, tx_data, 8U, kPitchTxId);

    uint32_t rx_now = s_rx_count;
    bool has_new_rx = (rx_now != s_last_rx_seen);
    s_last_rx_seen = rx_now;

    DmMotorSnapshot snap = {0};
    (void)DmMotorGetSnapshot(&s_pitch_motor, &snap);
    bool online = PeripheralIsOnline(&s_pitch_motor.guard) &&
                  snap.angle_initialized && (rx_now > 0U);

    if (online)
    {
      s_ever_online = true;
      if (s_zero_sampling && has_new_rx && isfinite(snap.raw_angle))
      {
        s_zero_sample_sum += (double)snap.raw_angle;
        s_zero_sample_count++;
        if (s_zero_sample_count >= kDemoZeroSampleTarget)
        {
          s_zero_raw_rad = (float)(s_zero_sample_sum /
                                   (double)s_zero_sample_count);
          s_zero_set = true;
          s_zero_sampling = false;
          s_raw_rel_min = 0.0f;
          s_raw_rel_max = 0.0f;
          s_sweep_inited = true;
        }
      }

      float raw_rel = snap.raw_angle - (s_zero_set ? s_zero_raw_rad : 0.0f);
      if (isfinite(raw_rel))
      {
        if (!s_sweep_inited)
        {
          s_raw_rel_min = raw_rel;
          s_raw_rel_max = raw_rel;
          s_sweep_inited = true;
        }
        else
        {
          if (raw_rel < s_raw_rel_min)
          {
            s_raw_rel_min = raw_rel;
          }
          if (raw_rel > s_raw_rel_max)
          {
            s_raw_rel_max = raw_rel;
          }
        }
      }
    }

    uint8_t action = 0U;
    while (DequeueAction(&action))
    {
      switch ((PitchZeroActionId)action)
      {
      case kDemoActionSampleZero:
        if (online)
        {
          s_zero_sampling = true;
          s_zero_sample_count = 0U;
          s_zero_sample_sum = 0.0;
        }
        break;

      case kDemoActionResetSweep:
        if (online && isfinite(snap.raw_angle))
        {
          float raw_rel = snap.raw_angle - (s_zero_set ? s_zero_raw_rad : 0.0f);
          s_raw_rel_min = raw_rel;
          s_raw_rel_max = raw_rel;
          s_sweep_inited = true;
        }
        else
        {
          s_raw_rel_min = 0.0f;
          s_raw_rel_max = 0.0f;
          s_sweep_inited = false;
        }
        break;

      case kDemoActionToggleDir:
        s_dir_inverted = !s_dir_inverted;
        break;

      case kDemoActionClearZero:
        s_zero_sampling = false;
        s_zero_sample_count = 0U;
        s_zero_sample_sum = 0.0;
        s_zero_set = false;
        s_zero_raw_rad = 0.0f;
        s_raw_rel_min = 0.0f;
        s_raw_rel_max = 0.0f;
        s_sweep_inited = false;
        break;

      default:
        break;
      }
    }

    uint16_t status = (uint16_t)kDemoStatusDisOnly;
    if (online)
    {
      status |= (uint16_t)kDemoStatusOnline;
    }
    if (s_zero_set)
    {
      status |= (uint16_t)kDemoStatusZeroSet;
    }
    if (s_zero_sampling)
    {
      status |= (uint16_t)kDemoStatusSampling;
    }
    if (s_sweep_inited)
    {
      status |= (uint16_t)kDemoStatusSweepOk;
    }
    if (s_dir_inverted)
    {
      status |= (uint16_t)kDemoStatusDirInv;
    }
    if (online && snap.error_code >= 2U)
    {
      status |= (uint16_t)kDemoStatusDmErr;
    }
    if (s_ever_online && !online)
    {
      status |= (uint16_t)kDemoStatusLinkLost;
    }

    float dir_sign = s_dir_inverted ? -1.0f : 1.0f;
    float zero_raw = s_zero_set ? s_zero_raw_rad : 0.0f;
    float raw_rad = online ? snap.raw_angle : 0.0f;
    float raw_rel = online ? (raw_rad - zero_raw) : 0.0f;
    float rel_rad = dir_sign * raw_rel;
    float pitch_min =
        s_sweep_inited ? (s_dir_inverted ? -s_raw_rel_max : s_raw_rel_min)
                       : 0.0f;
    float pitch_max =
        s_sweep_inited ? (s_dir_inverted ? -s_raw_rel_min : s_raw_rel_max)
                       : 0.0f;
    float temp_max =
        online ? fmaxf(snap.temperature_mos, snap.temperature_rotor) : 0.0f;

    PitchZeroTelemetryFrame frame;
    memset(&frame, 0, sizeof(frame));
    frame.head[0] = kDemoFrameHead0;
    frame.head[1] = kDemoFrameHead1;
    frame.t_ms = now_ms;
    frame.status_bits = status;
    frame.raw_rad = SanitizeFloat(raw_rad);
    frame.raw_deg = SanitizeFloat(raw_rad * kRadToDeg);
    frame.zero_angle = SanitizeFloat(dir_sign * zero_raw);
    frame.rel_rad = SanitizeFloat(rel_rad);
    frame.rel_deg = SanitizeFloat(rel_rad * kRadToDeg);
    frame.pitch_min = SanitizeFloat(pitch_min);
    frame.pitch_max = SanitizeFloat(pitch_max);
    frame.omega = SanitizeFloat(online ? (dir_sign * snap.omega) : 0.0f);
    frame.temp_max = SanitizeFloat(temp_max);
    frame.rx_count = rx_now;

    uint8_t *raw = (uint8_t *)&frame;
    const uint16_t crc_offset = (uint16_t)(sizeof(PitchZeroTelemetryFrame) - 2U);
    WriteU16Le(&raw[crc_offset], CalcCrc16Modbus(raw, crc_offset));
    (void)UartTransmitTry(&huart7, raw, (uint16_t)sizeof(frame));

    osDelay(kDemoLoopPeriodMs);
  }
}

void BoardRtosInit(void)
{
  (void)osThreadNew(PitchZeroTask, NULL, &s_demo_task_attr);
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
