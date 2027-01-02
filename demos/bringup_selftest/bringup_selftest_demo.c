/**
 * @file bringup_selftest_demo.c
 * @brief 整车零力矩在线/连线自检固件（9 电机 + 3 路 FDCAN 错线抓包 + DT7 + BMI088 + 裁判系统）
 * @note
 * - 绝对零力矩安全设计：永远不发送 0xFC（DM 使能），永远不发送非零 DJI 电流。
 * - 每 20 ms 向 FDCAN1(0x003 拨弹盘)、FDCAN2(0x001 Yaw)、FDCAN3(0x002 Pitch) 发送 0xFD 失能保活探测，
 *   并向 FDCAN1/FDCAN3 的 0x200 发送全零电流帧保持 C620 处于 0 A。
 * - 监听三路 FDCAN 所有异常/错线 ID，锁存 (bus * 10000 + std_id) 上报至 seria（UART7 / 115200 bps / 50 Hz）。
 * - 下行指令：0x02 0x01 广播单次 0xFB 清除 DM4310 故障；0x02 0x02 清除错线 ID 锁存；0x02 0x03 归零帧计数器。
 */

#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "task.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "app_referee.h"
#include "app_seria_link.h"
#include "board_config.h"
#include "bsp_critical.h"
#include "bsp_fdcan.h"
#include "bsp_uart.h"
#include "dev_bmi088.h"
#include "dev_dji_dt7.h"
#include "dev_dji_motor.h"
#include "dev_dm_motor.h"
#include "dev_peripheral.h"

#define APP_M3508_GEAR_RATIO (3591.0f / 187.0f)
#define PITCH_ZERO_ANGLE_RAD 2.8410f

#define CHASSIS_GROUP_TX_ID 0x200U
#define FRIC_GROUP_TX_ID 0x200U
#define YAW_TX_ID 0x01U
#define YAW_RX_ID 0x11U
#define PITCH_TX_ID 0x02U
#define PITCH_RX_ID 0x12U
#define DIAL_TX_ID 0x03U
#define DIAL_RX_ID 0x13U

#define FRIC_LEFT_RX_ID 0x202U
#define FRIC_RIGHT_RX_ID 0x201U

enum
{
  kWheelLf = 0,
  kWheelLb = 1,
  kWheelRb = 2,
  kWheelRf = 3,
  kWheelCount = 4,
  kFricLeft = 0,
  kFricRight = 1,
  kFricCount = 2,
  kLoopPeriodMs = 5U,
  kProbePeriodMs = 20U,
  kTelemetryPeriodMs = 20U,
};

typedef enum
{
  kSelftestBitLfOk = (1U << 0),
  kSelftestBitLbOk = (1U << 1),
  kSelftestBitRbOk = (1U << 2),
  kSelftestBitRfOk = (1U << 3),
  kSelftestBitDialOk = (1U << 4),
  kSelftestBitYawOk = (1U << 5),
  kSelftestBitPitchOk = (1U << 6),
  kSelftestBitFricLOk = (1U << 7),
  kSelftestBitFricROk = (1U << 8),
  kSelftestBitRcOk = (1U << 9),
  kSelftestBitImuOk = (1U << 10),
  kSelftestBitRefOk = (1U << 11),
  kSelftestBitDmErr = (1U << 12),
  kSelftestBitCanUnk = (1U << 13),
  kSelftestBitTempWarn = (1U << 14),
  kSelftestBitAllReqOk = (1U << 15),
} SelftestOnlineBit;

typedef enum
{
  kActionClearDmFault = 0x01U,
  kActionClearUnknownCan = 0x02U,
  kActionResetCounters = 0x03U,
} SelftestActionId;

#pragma pack(push, 1)

// 110 B 上行帧：2B 帧头 + 106B 载荷（CH0..CH27）+ 2B CRC16-Modbus LE（50 Hz @ 115200 bps）
typedef struct
{
  uint8_t head[2];         // {0xAA, 0x55}
  uint32_t t_ms;           // CH0: 毫秒时间戳 (ms)
  uint16_t online_bits;    // CH1: SelftestOnlineBit
  uint16_t dm_err_packed;  // CH2: yaw[3:0] | pitch[7:4] | dial[11:8]
  uint16_t unknown_bus_id; // CH3: 0=无异常；否则 bus*10000 + std_id
  uint32_t can1_rx_cnt;    // CH4: FDCAN1 累计接收帧数
  uint32_t can2_rx_cnt;    // CH5: FDCAN2 累计接收帧数
  uint32_t can3_rx_cnt;    // CH6: FDCAN3 累计接收帧数
  uint32_t rc_rx_cnt;      // CH7: DT7 相对有效帧数
  float yaw_raw_rad;       // CH8: Yaw DM4310 原始角 (rad)
  float yaw_omega;         // CH9: Yaw 输出轴角速度 (rad/s)
  float pitch_raw_rad;     // CH10: Pitch DM4310 原始角 (rad)
  float pitch_rel_rad;     // CH11: Pitch 相对角 (rad, raw - 2.8410)
  float dial_raw_rad;      // CH12: 拨弹盘 DM4310 原始角 (rad)
  float dial_omega;        // CH13: 拨弹盘输出轴角速度 (rad/s)
  float w_lf_omega;        // CH14: 底盘 LF 轮输出角速度 (rad/s)
  float w_lb_omega;        // CH15: 底盘 LB 轮输出角速度 (rad/s)
  float w_rb_omega;        // CH16: 底盘 RB 轮输出角速度 (rad/s)
  float w_rf_omega;        // CH17: 底盘 RF 轮输出角速度 (rad/s)
  float fric_l_omega;      // CH18: 左摩擦轮角速度 (rad/s)
  float fric_r_omega;      // CH19: 右摩擦轮角速度 (rad/s)
  float rc_sw;             // CH20: DT7 开关编码 sw2 * 10 + sw1
  float rc_ch3;            // CH21: 左摇杆前后 (ch3)
  float rc_ch2;            // CH22: 左摇杆左右 (ch2)
  float rc_ch0;            // CH23: 右摇杆左右 (ch0)
  float rc_ch1;            // CH24: 右摇杆上下 (ch1)
  float rc_wheel;          // CH25: 左上拨轮
  float max_temp;          // CH26: 9 台电机最高温度 (degC)
  float imu_temp;          // CH27: BMI088 温度 (degC)
  uint16_t crc16;          // CRC16-Modbus LE
} BringupSelftestTelemetryFrame;

#pragma pack(pop)

_Static_assert(sizeof(BringupSelftestTelemetryFrame) == 110U,
               "BringupSelftestTelemetryFrame must be 110 bytes");

static const uint32_t kWheelRxIds[kWheelCount] = {0x201U, 0x202U, 0x203U,
                                                  0x204U};
static const int8_t kWheelDirs[kWheelCount] = {1, 1, -1, -1};
static const uint32_t kFricRxIds[kFricCount] = {FRIC_LEFT_RX_ID,
                                                FRIC_RIGHT_RX_ID};
static const int8_t kFricDirs[kFricCount] = {1, -1};
static const float kTempWarnC = 65.0f;

static DjiMotor s_wheels[kWheelCount];
static DjiMotor s_frics[kFricCount];
static DmMotor s_yaw;
static DmMotor s_pitch;
static DmMotor s_dial;
static SeriaLink s_link;

static volatile uint32_t s_can1_rx_cnt = 0U;
static volatile uint32_t s_can2_rx_cnt = 0U;
static volatile uint32_t s_can3_rx_cnt = 0U;
static volatile uint16_t s_unknown_bus_id = 0U;
static volatile bool s_has_unknown_can = false;

static uint32_t s_rc_rx_base = 0U;
static bool s_clear_dm_fault_req = false;
static bool s_has_probe_tx = false;
static uint32_t s_last_probe_ms = 0U;
static bool s_has_telemetry_tx = false;
static uint32_t s_last_telemetry_ms = 0U;

static const osThreadAttr_t s_task_attr = {
    .name = "BringupSelftest",
    .stack_size = 1024 * 4,
    .priority = (osPriority_t)osPriorityNormal,
};

static float SanitizeFloat(float v)
{
  return isfinite(v) ? v : 0.0f;
}

static bool StateIsOnline(PeripheralState state)
{
  return (state == kPeripheralStateDisabled) ||
         (state == kPeripheralStateEnabled);
}

static void LatchUnknownCanId(uint8_t bus_num, uint32_t std_id)
{
  uint16_t encoded =
      (uint16_t)((uint32_t)bus_num * 10000U + (std_id & 0x7FFU));
  s_unknown_bus_id = encoded;
  s_has_unknown_can = true;
}

static void Fdcan1RxCallback(uint32_t std_id, uint8_t *rx_buffer)
{
  if (rx_buffer == NULL)
  {
    return;
  }
  s_can1_rx_cnt++;
  for (uint8_t i = 0U; i < (uint8_t)kWheelCount; ++i)
  {
    if (std_id == kWheelRxIds[i])
    {
      DjiMotorUpdate(&s_wheels[i], rx_buffer);
      return;
    }
  }
  if (std_id == DIAL_RX_ID)
  {
    DmMotorUpdate(&s_dial, rx_buffer);
    return;
  }
  LatchUnknownCanId(1U, std_id);
}

static void Fdcan2RxCallback(uint32_t std_id, uint8_t *rx_buffer)
{
  if (rx_buffer == NULL)
  {
    return;
  }
  s_can2_rx_cnt++;
  if (std_id == YAW_RX_ID)
  {
    DmMotorUpdate(&s_yaw, rx_buffer);
    return;
  }
  LatchUnknownCanId(2U, std_id);
}

static void Fdcan3RxCallback(uint32_t std_id, uint8_t *rx_buffer)
{
  if (rx_buffer == NULL)
  {
    return;
  }
  s_can3_rx_cnt++;
  for (uint8_t i = 0U; i < (uint8_t)kFricCount; ++i)
  {
    if (std_id == kFricRxIds[i])
    {
      DjiMotorUpdate(&s_frics[i], rx_buffer);
      return;
    }
  }
  if (std_id == PITCH_RX_ID)
  {
    DmMotorUpdate(&s_pitch, rx_buffer);
    return;
  }
  LatchUnknownCanId(3U, std_id);
}

static void SelftestUartRxCallback(uint8_t *rx_buffer, uint16_t rx_length)
{
  SeriaLinkFeedBytes(&s_link, rx_buffer, rx_length);
}

static void ProcessCommands(const Dt7Snapshot *rc)
{
  SeriaRxCommand cmd;
  while (SeriaLinkPollCommand(&s_link, &cmd))
  {
    if (cmd.cmd != (uint8_t)kSeriaCmdAction)
    {
      continue;
    }
    switch (cmd.param_id)
    {
    case kActionClearDmFault:
      s_clear_dm_fault_req = true;
      break;
    case kActionClearUnknownCan:
    {
      uint32_t primask = BspEnterCritical();
      s_unknown_bus_id = 0U;
      s_has_unknown_can = false;
      BspExitCritical(primask);
      break;
    }
    case kActionResetCounters:
    {
      uint32_t primask = BspEnterCritical();
      s_can1_rx_cnt = 0U;
      s_can2_rx_cnt = 0U;
      s_can3_rx_cnt = 0U;
      BspExitCritical(primask);
      s_rc_rx_base = (rc != NULL) ? rc->frame_count : 0U;
      break;
    }
    default:
      break;
    }
  }
}

static void SendZeroTorqueProbes(void)
{
  uint8_t zero_frame[8] = {0};
  uint8_t dm_frame[8] = {0};

  // C620 显式保持 0 A
  (void)FdcanTransmit(&hfdcan1, zero_frame, 8U, CHASSIS_GROUP_TX_ID);
  (void)FdcanTransmit(&hfdcan3, zero_frame, 8U, FRIC_GROUP_TX_ID);

  // DM4310：默认仅发送 0xFD 失能保活；清错请求触发单次 0xFB 脉冲，绝不发送 0xFC
  if (s_clear_dm_fault_req)
  {
    s_clear_dm_fault_req = false;
    DmMotorPackClearError(&s_dial, dm_frame);
    (void)FdcanTransmit(&hfdcan1, dm_frame, 8U, DmMotorTxId(&s_dial));
    DmMotorPackClearError(&s_yaw, dm_frame);
    (void)FdcanTransmit(&hfdcan2, dm_frame, 8U, DmMotorTxId(&s_yaw));
    DmMotorPackClearError(&s_pitch, dm_frame);
    (void)FdcanTransmit(&hfdcan3, dm_frame, 8U, DmMotorTxId(&s_pitch));
    return;
  }

  DmMotorPackDisable(&s_dial, dm_frame);
  (void)FdcanTransmit(&hfdcan1, dm_frame, 8U, DmMotorTxId(&s_dial));
  DmMotorPackDisable(&s_yaw, dm_frame);
  (void)FdcanTransmit(&hfdcan2, dm_frame, 8U, DmMotorTxId(&s_yaw));
  DmMotorPackDisable(&s_pitch, dm_frame);
  (void)FdcanTransmit(&hfdcan3, dm_frame, 8U, DmMotorTxId(&s_pitch));
}

static void BringupSelftestTask(void *argument)
{
  (void)argument;

  PeripheralManagerInit();

  Dt7Init();
  UartInit(&huart5, Dt7RxCallback);
  (void)PeripheralManagerRegister(&g_dt7_object.guard, false);

  RefereeInit(&g_referee, &huart1, &huart1);
  (void)PeripheralManagerRegister(&g_referee.guard, false);

  (void)SeriaLinkInit(&s_link, &huart7, kSeriaDefaultBaudrate,
                      SelftestUartRxCallback);

  // 关闭恒温与开机运动标定，保证非固连/晃动控制板也能正常启动并上报在线状态与温度
  Bmi088ImuConfig imu_cfg;
  Bmi088ImuConfigInit(&imu_cfg, (float)kLoopPeriodMs * 0.001f);
  imu_cfg.cs_pins.accel_cs_port = BMI088_ACCEL_CS_GPIO_Port;
  imu_cfg.cs_pins.accel_cs_pin = BMI088_ACCEL_CS_Pin;
  imu_cfg.cs_pins.gyro_cs_port = BMI088_GYRO_CS_GPIO_Port;
  imu_cfg.cs_pins.gyro_cs_pin = BMI088_GYRO_CS_Pin;
  imu_cfg.is_heater_enabled = false;
  imu_cfg.is_auto_calibrate_enabled = false;
  imu_cfg.is_init_euler_from_accel_enabled = false;
  imu_cfg.temp_read_divider = 10U;
  (void)Bmi088ImuInit(&g_bmi088, &hspi2, &imu_cfg);
  (void)PeripheralManagerRegister(&g_bmi088.guard, false);

  PidConfig dummy_pid = {
      .kp = 0.0f,
      .ki = 0.0f,
      .kd = 0.0f,
      .sampling_time = 0.005f,
      .inv_dt = 200.0f,
      .output_max = 0.0f,
      .integral_max = 0.0f,
  };
  for (uint8_t i = 0U; i < (uint8_t)kWheelCount; ++i)
  {
    DjiMotorInit(&s_wheels[i], kDjiMotorM3508, kDjiMotorModeSpeed, &dummy_pid,
                 NULL);
    s_wheels[i].state.id = kWheelRxIds[i];
    DjiMotorSetDirection(&s_wheels[i], kWheelDirs[i]);
    DjiMotorDisable(&s_wheels[i]);
    (void)PeripheralManagerRegister(&s_wheels[i].guard, false);
  }
  for (uint8_t i = 0U; i < (uint8_t)kFricCount; ++i)
  {
    DjiMotorInit(&s_frics[i], kDjiMotorM3508, kDjiMotorModeSpeed, &dummy_pid,
                 NULL);
    s_frics[i].state.id = kFricRxIds[i];
    DjiMotorSetDirection(&s_frics[i], kFricDirs[i]);
    DjiMotorDisable(&s_frics[i]);
    (void)PeripheralManagerRegister(&s_frics[i].guard, false);
  }

  DmMotorInit(&s_dial, kDmMotorTypeJ4310, kDmMotorModeMit, DIAL_TX_ID,
              DIAL_RX_ID);
  DmMotorSetDirection(&s_dial, 1);
  (void)PeripheralManagerRegister(&s_dial.guard, false);

  DmMotorInit(&s_yaw, kDmMotorTypeJ4310, kDmMotorModeMit, YAW_TX_ID,
              YAW_RX_ID);
  DmMotorSetDirection(&s_yaw, 1);
  (void)PeripheralManagerRegister(&s_yaw.guard, false);

  DmMotorInit(&s_pitch, kDmMotorTypeJ4310, kDmMotorModeMit, PITCH_TX_ID,
              PITCH_RX_ID);
  DmMotorSetDirection(&s_pitch, -1);
  (void)PeripheralManagerRegister(&s_pitch.guard, false);

  FdcanInit(&hfdcan1, Fdcan1RxCallback);
  FdcanInit(&hfdcan2, Fdcan2RxCallback);
  FdcanInit(&hfdcan3, Fdcan3RxCallback);

  for (;;)
  {
    uint32_t now_ms = HAL_GetTick();

    if (g_bmi088.is_inited && !PeripheralIsFault(&g_bmi088.guard))
    {
      (void)Bmi088ImuUpdate(&g_bmi088);
    }
    RefereeUpdate(&g_referee);
    PeripheralManagerUpdateAll(now_ms);

    Dt7Snapshot rc = {0};
    (void)Dt7GetSnapshot(&rc);
    ProcessCommands(&rc);

    if (!s_has_probe_tx || (uint32_t)(now_ms - s_last_probe_ms) >= kProbePeriodMs)
    {
      s_last_probe_ms = now_ms;
      s_has_probe_tx = true;
      SendZeroTorqueProbes();
    }

    if (!s_has_telemetry_tx ||
        (uint32_t)(now_ms - s_last_telemetry_ms) >= kTelemetryPeriodMs)
    {
      s_last_telemetry_ms = now_ms;
      s_has_telemetry_tx = true;

      DjiMotorSnapshot w_snaps[kWheelCount];
      DjiMotorSnapshot f_snaps[kFricCount];
      DmMotorSnapshot yaw_snap = {0};
      DmMotorSnapshot pitch_snap = {0};
      DmMotorSnapshot dial_snap = {0};

      for (uint8_t i = 0U; i < (uint8_t)kWheelCount; ++i)
      {
        memset(&w_snaps[i], 0, sizeof(w_snaps[i]));
        (void)DjiMotorGetSnapshot(&s_wheels[i], &w_snaps[i]);
      }
      for (uint8_t i = 0U; i < (uint8_t)kFricCount; ++i)
      {
        memset(&f_snaps[i], 0, sizeof(f_snaps[i]));
        (void)DjiMotorGetSnapshot(&s_frics[i], &f_snaps[i]);
      }
      (void)DmMotorGetSnapshot(&s_yaw, &yaw_snap);
      (void)DmMotorGetSnapshot(&s_pitch, &pitch_snap);
      (void)DmMotorGetSnapshot(&s_dial, &dial_snap);

      uint16_t bits = 0U;
      float max_temp = 0.0f;

      bool lf_ok = StateIsOnline(w_snaps[kWheelLf].guard_state);
      bool lb_ok = StateIsOnline(w_snaps[kWheelLb].guard_state);
      bool rb_ok = StateIsOnline(w_snaps[kWheelRb].guard_state);
      bool rf_ok = StateIsOnline(w_snaps[kWheelRf].guard_state);
      bool fric_l_ok = StateIsOnline(f_snaps[kFricLeft].guard_state);
      bool fric_r_ok = StateIsOnline(f_snaps[kFricRight].guard_state);
      bool dial_ok = StateIsOnline(dial_snap.guard_state);
      bool yaw_ok = StateIsOnline(yaw_snap.guard_state);
      bool pitch_ok = StateIsOnline(pitch_snap.guard_state);
      bool rc_ok = PeripheralIsOnline(&g_dt7_object.guard);
      bool imu_ok = g_bmi088.is_inited && PeripheralIsOnline(&g_bmi088.guard) &&
                    !PeripheralIsFault(&g_bmi088.guard);
      bool ref_ok = PeripheralIsOnline(&g_referee.guard);

      uint8_t yaw_err = yaw_ok ? (uint8_t)(yaw_snap.error_code & 0x0FU) : 0U;
      uint8_t pitch_err =
          pitch_ok ? (uint8_t)(pitch_snap.error_code & 0x0FU) : 0U;
      uint8_t dial_err = dial_ok ? (uint8_t)(dial_snap.error_code & 0x0FU) : 0U;
      bool dm_err =
          (yaw_ok && DmMotorErrorIsFault(yaw_snap.error_code)) ||
          (pitch_ok && DmMotorErrorIsFault(pitch_snap.error_code)) ||
          (dial_ok && DmMotorErrorIsFault(dial_snap.error_code));

      if (lf_ok)
      {
        bits |= (uint16_t)kSelftestBitLfOk;
      }
      if (lb_ok)
      {
        bits |= (uint16_t)kSelftestBitLbOk;
      }
      if (rb_ok)
      {
        bits |= (uint16_t)kSelftestBitRbOk;
      }
      if (rf_ok)
      {
        bits |= (uint16_t)kSelftestBitRfOk;
      }
      if (dial_ok)
      {
        bits |= (uint16_t)kSelftestBitDialOk;
      }
      if (yaw_ok)
      {
        bits |= (uint16_t)kSelftestBitYawOk;
      }
      if (pitch_ok)
      {
        bits |= (uint16_t)kSelftestBitPitchOk;
      }
      if (fric_l_ok)
      {
        bits |= (uint16_t)kSelftestBitFricLOk;
      }
      if (fric_r_ok)
      {
        bits |= (uint16_t)kSelftestBitFricROk;
      }
      if (rc_ok)
      {
        bits |= (uint16_t)kSelftestBitRcOk;
      }
      if (imu_ok)
      {
        bits |= (uint16_t)kSelftestBitImuOk;
      }
      if (ref_ok)
      {
        bits |= (uint16_t)kSelftestBitRefOk;
      }
      if (dm_err)
      {
        bits |= (uint16_t)kSelftestBitDmErr;
      }

      uint32_t c1, c2, c3;
      uint16_t unk;
      bool has_unk;
      uint32_t primask = BspEnterCritical();
      c1 = s_can1_rx_cnt;
      c2 = s_can2_rx_cnt;
      c3 = s_can3_rx_cnt;
      unk = s_unknown_bus_id;
      has_unk = s_has_unknown_can;
      BspExitCritical(primask);

      if (has_unk)
      {
        bits |= (uint16_t)kSelftestBitCanUnk;
      }

      for (uint8_t i = 0U; i < (uint8_t)kWheelCount; ++i)
      {
        max_temp = fmaxf(max_temp, w_snaps[i].temperature);
      }
      for (uint8_t i = 0U; i < (uint8_t)kFricCount; ++i)
      {
        max_temp = fmaxf(max_temp, f_snaps[i].temperature);
      }
      max_temp = fmaxf(max_temp, fmaxf(yaw_snap.temperature_mos,
                                       yaw_snap.temperature_rotor));
      max_temp = fmaxf(max_temp, fmaxf(pitch_snap.temperature_mos,
                                       pitch_snap.temperature_rotor));
      max_temp = fmaxf(max_temp, fmaxf(dial_snap.temperature_mos,
                                       dial_snap.temperature_rotor));
      if (max_temp >= kTempWarnC)
      {
        bits |= (uint16_t)kSelftestBitTempWarn;
      }

      bool all_req_ok = lf_ok && lb_ok && rb_ok && rf_ok && dial_ok && yaw_ok &&
                        pitch_ok && fric_l_ok && fric_r_ok && rc_ok &&
                        !dm_err && !has_unk;
      if (all_req_ok)
      {
        bits |= (uint16_t)kSelftestBitAllReqOk;
      }

      BringupSelftestTelemetryFrame frame;
      memset(&frame, 0, sizeof(frame));
      frame.head[0] = (uint8_t)kSeriaFrameHead0;
      frame.head[1] = (uint8_t)kSeriaFrameHead1;
      frame.t_ms = now_ms;
      frame.online_bits = bits;
      frame.dm_err_packed = (uint16_t)((yaw_err & 0x0FU) |
                                       ((pitch_err & 0x0FU) << 4) |
                                       ((dial_err & 0x0FU) << 8));
      frame.unknown_bus_id = has_unk ? unk : 0U;
      frame.can1_rx_cnt = c1;
      frame.can2_rx_cnt = c2;
      frame.can3_rx_cnt = c3;
      frame.rc_rx_cnt = (rc.frame_count >= s_rc_rx_base)
                            ? (rc.frame_count - s_rc_rx_base)
                            : 0U;
      frame.yaw_raw_rad = yaw_ok ? SanitizeFloat(yaw_snap.raw_angle) : 0.0f;
      frame.yaw_omega = yaw_ok ? SanitizeFloat(yaw_snap.omega) : 0.0f;
      frame.pitch_raw_rad =
          pitch_ok ? SanitizeFloat(pitch_snap.raw_angle) : 0.0f;
      frame.pitch_rel_rad =
          pitch_ok ? SanitizeFloat(pitch_snap.raw_angle - PITCH_ZERO_ANGLE_RAD)
                   : 0.0f;
      frame.dial_raw_rad = dial_ok ? SanitizeFloat(dial_snap.raw_angle) : 0.0f;
      frame.dial_omega = dial_ok ? SanitizeFloat(dial_snap.omega) : 0.0f;
      frame.w_lf_omega =
          lf_ok ? SanitizeFloat(w_snaps[kWheelLf].omega / APP_M3508_GEAR_RATIO)
                : 0.0f;
      frame.w_lb_omega =
          lb_ok ? SanitizeFloat(w_snaps[kWheelLb].omega / APP_M3508_GEAR_RATIO)
                : 0.0f;
      frame.w_rb_omega =
          rb_ok ? SanitizeFloat(w_snaps[kWheelRb].omega / APP_M3508_GEAR_RATIO)
                : 0.0f;
      frame.w_rf_omega =
          rf_ok ? SanitizeFloat(w_snaps[kWheelRf].omega / APP_M3508_GEAR_RATIO)
                : 0.0f;
      frame.fric_l_omega =
          fric_l_ok ? SanitizeFloat(f_snaps[kFricLeft].omega) : 0.0f;
      frame.fric_r_omega =
          fric_r_ok ? SanitizeFloat(f_snaps[kFricRight].omega) : 0.0f;
      frame.rc_sw = (float)(rc.rocker.sw2 * 10 + rc.rocker.sw1);
      frame.rc_ch3 = (float)rc.rocker.ch3;
      frame.rc_ch2 = (float)rc.rocker.ch2;
      frame.rc_ch0 = (float)rc.rocker.ch0;
      frame.rc_ch1 = (float)rc.rocker.ch1;
      frame.rc_wheel = (float)rc.rocker.wheel;
      frame.max_temp = SanitizeFloat(max_temp);
      frame.imu_temp = imu_ok ? SanitizeFloat(g_bmi088.temperature) : 0.0f;

      (void)SeriaLinkSendFrame(&s_link, (uint8_t *)&frame,
                               (uint16_t)sizeof(frame));
    }

    osDelay(kLoopPeriodMs);
  }
}

void board_init(void)
{
  board_core_init();
  board_gpio_init();
  board_dma_init();
  board_init_fdcan1();
  board_init_fdcan2();
  board_init_fdcan3();
  board_init_uart5();
  board_init_uart7();
  board_init_usart1();
  board_init_spi2();
  board_init_tim3();
}

void BoardRtosInit(void)
{
  (void)osThreadNew(BringupSelftestTask, NULL, &s_task_attr);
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
