/**
 * @file pitch_zero_demo.c
 * @brief Pitch 轴 DM4310 零位角与机械限位只读测算 Demo（零控制、纯 0xFD 失能查询）
 * @note
 * - 仅初始化 FDCAN3（PD13 TX / PD12 RX）与 UART7（PE8 TX / PE7 RX @ 921600 bps）。
 * - 绝不发送 0xFC 使能帧、MIT 力矩帧或 0xFE 写零点指令，仅以 50 Hz 发送 0xFD 失能查询帧。
 * - 不启用 IWDG、BMI088、DT7、裁判系统及任何控制闭环，方便飞线状态下手动摆动测算零位。
 */

#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "task.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "alg_conversion.h"
#include "board_config.h"
#include "bsp_critical.h"
#include "bsp_fdcan.h"
#include "bsp_uart.h"
#include "dev_dm_motor.h"
#include "dev_peripheral.h"

enum
{
  kPitchTxId = 0x02U,
  kPitchRxId = 0x12U,
  kDemoLoopPeriodMs = 20U,      // 50 Hz 发送 0xFD 查询帧
  kDemoOnlinePrintMs = 100U,    // 10 Hz 在线状态打印
  kDemoOfflinePrintMs = 500U,   // 2 Hz 离线等待提示
  kDemoZeroSampleTarget = 25U,  // 零位均值采样帧数（约 0.5 s）
  kDemoTxChunkBytes = 480U,     // 小于 kUartBufferSize (512 B)
  kDemoTxWaitMaxMs = 20U,
};

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static DmMotor s_pitch_motor;
static volatile uint32_t s_rx_count = 0U;
static volatile uint8_t s_pending_cmd = 0U;

static uint32_t s_tx_count = 0U;
static uint32_t s_last_rx_seen = 0U;
static uint32_t s_last_print_ms = 0U;
static bool s_has_printed = false;
static bool s_ever_online = false;

static bool s_zero_set = false;
static float s_zero_raw_rad = 0.0f;
static bool s_zero_sampling = false;
static uint32_t s_zero_sample_count = 0U;
static double s_zero_sample_sum = 0.0;

static bool s_sweep_inited = false;
static float s_rel_min_rad = 0.0f;
static float s_rel_max_rad = 0.0f;

static char s_line_buf[256];
static char s_summary_buf[1024];

static const osThreadAttr_t s_demo_task_attr = {
    .name = "PitchZeroDemo",
    .stack_size = 1024 * 4,
    .priority = (osPriority_t)osPriorityNormal,
};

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
  for (uint16_t i = rx_length; i > 0U; --i)
  {
    uint8_t ch = rx_buffer[i - 1U];
    if (ch >= 0x20U && ch <= 0x7EU)
    {
      s_pending_cmd = ch;
      return;
    }
  }
}

static uint8_t ConsumePendingCmd(void)
{
  uint32_t primask = BspEnterCritical();
  uint8_t cmd = s_pending_cmd;
  s_pending_cmd = 0U;
  BspExitCritical(primask);
  return cmd;
}

static void FormatFixed3(char *buf, size_t buf_size, float val)
{
  if (buf == NULL || buf_size == 0U)
  {
    return;
  }
  if (!isfinite(val))
  {
    (void)snprintf(buf, buf_size, "NaN");
    return;
  }

  bool neg = (val < 0.0f);
  float scaled_f = fabsf(val) * 1000.0f;
  uint32_t milli = (uint32_t)(scaled_f + 0.5f);
  if (milli == 0U)
  {
    neg = false;
  }
  uint32_t whole = milli / 1000U;
  uint32_t frac = milli % 1000U;
  (void)snprintf(buf, buf_size, "%s%lu.%03lu", neg ? "-" : "",
                 (unsigned long)whole, (unsigned long)frac);
}

static void DemoPrint(const char *str)
{
  if (str == NULL)
  {
    return;
  }
  size_t total_len = strlen(str);
  size_t offset = 0U;
  while (offset < total_len)
  {
    size_t chunk = total_len - offset;
    if (chunk > kDemoTxChunkBytes)
    {
      chunk = kDemoTxChunkBytes;
    }
    uint32_t waited = 0U;
    while (!UartTransmitTry(&huart7, (uint8_t *)(str + offset),
                            (uint16_t)chunk))
    {
      if (waited >= kDemoTxWaitMaxMs)
      {
        break;
      }
      osDelay(1U);
      waited++;
    }
    offset += chunk;
  }
}

static void DemoPrintHelp(void)
{
  DemoPrint(
      "\r\n"
      "============================================================\r\n"
      "  Pitch DM4310 Zero-Angle Calibration Demo (DISABLE-ONLY)\r\n"
      "============================================================\r\n"
      "  FDCAN3 : PD13(TX) / PD12(RX) @ 1 Mbps | TX=0x02 RX=0x12\r\n"
      "  UART7  : PE8(TX)  / PE7(RX)  @ 921600 bps\r\n"
      "  Safety : Sends 0xFD ONLY (50 Hz). NO 0xFC enable, NO torque, NO 0xFE write.\r\n"
      "  Keys   :\r\n"
      "    z : Hold barrel level, press 'z' to sample 25-frame mean zero\r\n"
      "    r : Reset relative min/max sweep limits\r\n"
      "    p : Print paste-ready app_config.c snippet (+1 / -1 dir)\r\n"
      "    h : Show this help banner\r\n"
      "============================================================\r\n");
}

static void DemoPrintSummary(void)
{
  char s_zero_pos[24], s_zero_neg[24], s_zero_deg[24];
  char s_pmin_pos[24], s_pmax_pos[24], s_pmin_neg[24], s_pmax_neg[24];
  const float kRadToDeg = 180.0f / (float)M_PI;

  float zero_val = s_zero_set ? s_zero_raw_rad : 0.0f;
  float rmin = s_sweep_inited ? s_rel_min_rad : 0.0f;
  float rmax = s_sweep_inited ? s_rel_max_rad : 0.0f;

  FormatFixed3(s_zero_pos, sizeof(s_zero_pos), zero_val);
  FormatFixed3(s_zero_neg, sizeof(s_zero_neg), -zero_val);
  FormatFixed3(s_zero_deg, sizeof(s_zero_deg), zero_val * kRadToDeg);
  FormatFixed3(s_pmin_pos, sizeof(s_pmin_pos), rmin);
  FormatFixed3(s_pmax_pos, sizeof(s_pmax_pos), rmax);
  FormatFixed3(s_pmin_neg, sizeof(s_pmin_neg), -rmax);
  FormatFixed3(s_pmax_neg, sizeof(s_pmax_neg), -rmin);

  (void)snprintf(
      s_summary_buf, sizeof(s_summary_buf),
      "\r\n--- Summary (copy into caliper/src/app/app_config.c) ---\r\n"
      "Zero sampled : %s | zero_raw = %s rad (%s deg)\r\n"
      "Sweep raw    : [%s, %s] rad (relative to zero)\r\n"
      "\r\n"
      "[Case A] If raising barrel INCREASES raw_rad (direction = 1.0f):\r\n"
      "  .gimbal_pitch.direction  = 1.0f,\r\n"
      "  .gimbal_pitch.zero_angle = %sf,\r\n"
      "  .pitch_min = %sf, // recommend +0.02~0.03 margin\r\n"
      "  .pitch_max = %sf, // recommend -0.02~0.03 margin\r\n"
      "\r\n"
      "[Case B] If raising barrel DECREASES raw_rad (direction = -1.0f):\r\n"
      "  .gimbal_pitch.direction  = -1.0f,\r\n"
      "  .gimbal_pitch.zero_angle = %sf,\r\n"
      "  .pitch_min = %sf, // recommend +0.02~0.03 margin\r\n"
      "  .pitch_max = %sf, // recommend -0.02~0.03 margin\r\n"
      "----------------------------------------------------------\r\n",
      s_zero_set ? "YES" : "NO (using 0.000)", s_zero_pos, s_zero_deg,
      s_pmin_pos, s_pmax_pos, s_zero_pos, s_pmin_pos, s_pmax_pos, s_zero_neg,
      s_pmin_neg, s_pmax_neg);
  DemoPrint(s_summary_buf);
}

static void PitchZeroTask(void *argument)
{
  (void)argument;
  const float kRadToDeg = 180.0f / (float)M_PI;
  uint8_t tx_data[8];

  PeripheralManagerInit();
  DmMotorInit(&s_pitch_motor, kDmMotorTypeJ4310, kDmMotorModeMit, kPitchTxId,
              kPitchRxId);
  DmMotorSetDirection(&s_pitch_motor, 1);
  (void)PeripheralManagerRegister(&s_pitch_motor.guard, false);

  FdcanInit(&hfdcan3, PitchZeroFdcan3RxCallback);
  UartInit(&huart7, PitchZeroUartRxCallback);

  osDelay(50U);
  DemoPrintHelp();

  for (;;)
  {
    uint32_t now_ms = HAL_GetTick();
    PeripheralManagerUpdateAll(now_ms);

    // 仅发送 0xFD 失能查询帧：保持完全卸力、零控制输出、不写 Flash
    DmMotorPackDisable(&s_pitch_motor, tx_data);
    (void)FdcanTransmit(&hfdcan3, tx_data, 8U, kPitchTxId);
    s_tx_count++;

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
          s_rel_min_rad = 0.0f;
          s_rel_max_rad = 0.0f;
          s_sweep_inited = true;

          char s_zrad[24], s_zdeg[24];
          FormatFixed3(s_zrad, sizeof(s_zrad), s_zero_raw_rad);
          FormatFixed3(s_zdeg, sizeof(s_zdeg), s_zero_raw_rad * kRadToDeg);
          (void)snprintf(
              s_line_buf, sizeof(s_line_buf),
              "[ZERO] Sampled (%u frames): zero_raw = %s rad (%s deg). Sweep reset.\r\n",
              (unsigned int)s_zero_sample_count, s_zrad, s_zdeg);
          DemoPrint(s_line_buf);
        }
      }

      float rel_rad = snap.raw_angle - (s_zero_set ? s_zero_raw_rad : 0.0f);
      if (isfinite(rel_rad))
      {
        if (!s_sweep_inited)
        {
          s_rel_min_rad = rel_rad;
          s_rel_max_rad = rel_rad;
          s_sweep_inited = true;
        }
        else
        {
          if (rel_rad < s_rel_min_rad)
          {
            s_rel_min_rad = rel_rad;
          }
          if (rel_rad > s_rel_max_rad)
          {
            s_rel_max_rad = rel_rad;
          }
        }
      }
    }

    uint8_t cmd = ConsumePendingCmd();
    if (cmd == 'z' || cmd == 'Z')
    {
      if (!online)
      {
        DemoPrint("[ZERO] Motor offline (no 0x12 feedback). Check FDCAN3 wiring.\r\n");
      }
      else
      {
        s_zero_sampling = true;
        s_zero_sample_count = 0U;
        s_zero_sample_sum = 0.0;
        DemoPrint("[ZERO] Sampling 25 frames (~0.5 s)... keep barrel level!\r\n");
      }
    }
    else if (cmd == 'r' || cmd == 'R')
    {
      if (online && isfinite(snap.raw_angle))
      {
        float rel_rad = snap.raw_angle - (s_zero_set ? s_zero_raw_rad : 0.0f);
        s_rel_min_rad = rel_rad;
        s_rel_max_rad = rel_rad;
        s_sweep_inited = true;
      }
      else
      {
        s_rel_min_rad = 0.0f;
        s_rel_max_rad = 0.0f;
        s_sweep_inited = false;
      }
      DemoPrint("[SWEEP] Min/max reset.\r\n");
    }
    else if (cmd == 'p' || cmd == 'P')
    {
      DemoPrintSummary();
    }
    else if (cmd == 'h' || cmd == '?')
    {
      DemoPrintHelp();
    }

    uint32_t print_period =
        online ? kDemoOnlinePrintMs : kDemoOfflinePrintMs;
    if (!s_has_printed ||
        (uint32_t)(now_ms - s_last_print_ms) >= print_period)
    {
      s_last_print_ms = now_ms;
      s_has_printed = true;

      if (online)
      {
        float rel_rad = snap.raw_angle - (s_zero_set ? s_zero_raw_rad : 0.0f);
        char s_raw[20], s_raw_deg[20], s_rel[20], s_rel_deg[20];
        char s_min[20], s_max[20];
        FormatFixed3(s_raw, sizeof(s_raw), snap.raw_angle);
        FormatFixed3(s_raw_deg, sizeof(s_raw_deg), snap.raw_angle * kRadToDeg);
        FormatFixed3(s_rel, sizeof(s_rel), rel_rad);
        FormatFixed3(s_rel_deg, sizeof(s_rel_deg), rel_rad * kRadToDeg);
        FormatFixed3(s_min, sizeof(s_min), s_rel_min_rad);
        FormatFixed3(s_max, sizeof(s_max), s_rel_max_rad);

        (void)snprintf(
            s_line_buf, sizeof(s_line_buf),
            "[PITCH] raw=%s rad (%s deg) | rel=%s rad (%s deg) | "
            "sweep=[%s, %s] rad | err=%u T=%d/%dC rx=%lu\r\n",
            s_raw, s_raw_deg, s_rel, s_rel_deg, s_min, s_max,
            (unsigned int)snap.error_code, (int)snap.temperature_mos,
            (int)snap.temperature_rotor, (unsigned long)rx_now);
        DemoPrint(s_line_buf);
      }
      else
      {
        (void)snprintf(
            s_line_buf, sizeof(s_line_buf),
            "[WAIT] No 0x12 feedback on FDCAN3 (PD13/PD12), tx=0x02 "
            "(0xFD disable-only), tx_cnt=%lu%s\r\n",
            (unsigned long)s_tx_count,
            s_ever_online ? " (LINK LOST)" : "");
        DemoPrint(s_line_buf);
      }
    }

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
