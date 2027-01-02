#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "alg_conversion.h"
#include "app_debug.h"
#include "app_referee.h"
#include "app_robot_ctrl.h"
#include "dev_bmi088.h"
#include "dev_dji_dt7.h"
#include "dev_peripheral.h"

extern void HostResetEnv(void);
extern void HostSetTick(uint32_t tick_ms);
extern void HostAdvanceTick(uint32_t delta_ms);
extern void HostGetLastUartTx(const uint8_t **data, uint16_t *len);

const AppTaskConfig g_app_task_config = {
    .manager_period_ms = 10U,
    .gimbal_period_ms = 1U,
    .chassis_period_ms = 1U,
    .shoot_period_ms = 1U,
};

static FDCAN_HandleTypeDef s_fdcan1 = {.Instance = 1U};
static FDCAN_HandleTypeDef s_fdcan2 = {.Instance = 2U};
static FDCAN_HandleTypeDef s_fdcan3 = {.Instance = 3U};
static UART_HandleTypeDef s_uart7 = {.Instance = 7U};
static UART_HandleTypeDef s_usart2 = {.Instance = 2U};
static UART_HandleTypeDef s_usart3 = {.Instance = 3U};

static RobotSystem g_robot;

static bool DummyCanSend(void *bus, uint32_t std_id, const uint8_t data[8])
{
  (void)bus;
  (void)std_id;
  (void)data;
  return true;
}

static bool NearF(float a, float b, float tol)
{
  return fabsf(a - b) <= tol;
}

static uint16_t ReadU16Le(const uint8_t *p)
{
  return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void BuildCmdFrame(uint8_t cmd, uint8_t param_id, float value,
                          uint8_t out[10])
{
  out[0] = kDebugFrameHead0;
  out[1] = kDebugFrameHead1;
  out[2] = cmd;
  out[3] = param_id;
  memcpy(&out[4], &value, sizeof(float));
  uint16_t crc = DebugCrc16Modbus(out, 8U);
  out[8] = (uint8_t)(crc & 0xFFU);
  out[9] = (uint8_t)((crc >> 8) & 0xFFU);
}

static void SetupRobotAndDebug(void)
{
  HostResetEnv();
  HostSetTick(100U);

  AppChassisConfig ccfg = {
      .type = kMecanumWheel,
      .params = {0.22f, 0.22f},
      .wheel_radius = 0.0762f,
      .max_speed = 3.0f,
      .max_omega = 6.0f,
  };
  AppGimbalConfig gcfg = {
      .yaw_min = 0.0f,
      .yaw_max = 0.0f,
      .pitch_min = -0.35f,
      .pitch_max = 0.50f,
  };
  AppShootConfig scfg = {
      .friction_omega = 650.0f,
      .feed_angle = (2.0f * (float)M_PI) / 8.0f,
      .max_frequency = 12.0f,
  };
  const float m3508_ratio = 3591.0f / 187.0f;
  AppRobotMotorMap mmap = {
      .chassis =
          {
              [kAppWheelLf] = {&s_fdcan1, 0x200U, 0x201U, m3508_ratio, 0.0f, 1.0f},
              [kAppWheelLb] = {&s_fdcan1, 0x200U, 0x202U, m3508_ratio, 0.0f, 1.0f},
              [kAppWheelRb] = {&s_fdcan1, 0x200U, 0x203U, m3508_ratio, 0.0f, -1.0f},
              [kAppWheelRf] = {&s_fdcan1, 0x200U, 0x204U, m3508_ratio, 0.0f, -1.0f},
          },
      .gimbal_yaw = {&s_fdcan2, 0x01U, 0x11U, 1.0f, 0.0f, 1.0f},
      .gimbal_pitch = {&s_fdcan3, 0x02U, 0x12U, 1.0f, 0.0f, 1.0f},
      .shoot_friction =
          {
              [kAppFrictionLeft] = {&s_fdcan3, 0x200U, 0x201U, 1.0f, 0.0f, 1.0f},
              [kAppFrictionRight] = {&s_fdcan3, 0x200U, 0x202U, 1.0f, 0.0f, -1.0f},
          },
      .shoot_dial = {&s_fdcan1, 0x03U, 0x13U, 1.0f, 0.0f, 1.0f},
  };
  AppRobotTuningConfig tuning = {0};
  tuning.chassis.wheel_ladrc = (DjiMotorLadrcConfig){80.0f, 20.0f, 100.0f, 1U};
  tuning.chassis.follow_pid = (PidConfig){
      .kp = 4.5f,
      .sampling_time = 0.001f,
      .inv_dt = 1000.0f,
      .output_max = 6.0f,
  };
  tuning.chassis.spin_omega = 5.5f;
  tuning.chassis.motor_temp_warn_c = 70.0f;
  tuning.chassis.motor_temp_max_c = 85.0f;
  tuning.chassis.power_budget = (PowerBudgetConfig){
      .mode = kPowerModeRefereeOnly,
      .referee_buffer_target = 40.0f,
      .referee_buffer_danger = 15.0f,
      .referee_buffer_kp = 2.0f,
      .min_power_ratio = 0.7f,
  };
  tuning.chassis.fallback_buffer_energy = 60.0f;
  tuning.gimbal.yaw_pos_pid = (PidConfig){
      .kp = 12.0f,
      .sampling_time = 0.001f,
      .inv_dt = 1000.0f,
      .output_max = 15.0f,
  };
  tuning.gimbal.yaw_vel_pid = (PidConfig){
      .kp = 0.6f,
      .ki = 2.0f,
      .sampling_time = 0.001f,
      .inv_dt = 1000.0f,
      .output_max = 6.0f,
      .integral_max = 2.0f,
  };
  tuning.gimbal.use_ladrc_vel_loop = true;
  tuning.gimbal.yaw_vel_ladrc = (DjiMotorLadrcConfig){60.0f, 15.0f, 25.0f, 1U};
  tuning.gimbal.pitch_vel_ladrc = (DjiMotorLadrcConfig){60.0f, 14.0f, 25.0f, 1U};
  tuning.gimbal.yaw_td_r = 150.0f;
  tuning.gimbal.yaw_td_h = 0.015f;
  tuning.gimbal.use_imu_yaw_comp = true;
  tuning.gimbal.pitch_pos_pid = (PidConfig){
      .kp = 14.0f,
      .sampling_time = 0.001f,
      .inv_dt = 1000.0f,
      .output_max = 12.0f,
  };
  tuning.gimbal.pitch_vel_pid = (PidConfig){
      .kp = 0.55f,
      .ki = 2.5f,
      .sampling_time = 0.001f,
      .inv_dt = 1000.0f,
      .output_max = 6.0f,
      .integral_max = 3.0f,
  };
  tuning.gimbal.pitch_ff = (GimbalFeedforwardConfig){
      .enabled = true,
      .enable_velocity_ff = true,
      .enable_dynamic_ff = true,
      .enable_gravity_ff = true,
      .ka_acc = 0.035f,
      .kg_gravity = 0.8f,
      .gravity_zero_angle = 0.0f,
  };
  GravityCompConfigInit(&tuning.gimbal.pitch_gravity_comp);
  tuning.gimbal.pitch_gravity_comp.kg_gravity = 0.8f;
  tuning.gimbal.pitch_gravity_comp.com_phase_rad = 0.0f;
  tuning.gimbal.pitch_td_r = 120.0f;
  tuning.gimbal.pitch_td_h = 0.015f;
  tuning.gimbal.dm_temp_warn_c = 70.0f;
  tuning.gimbal.dm_temp_max_c = 85.0f;
  tuning.shoot.friction_ladrc = (DjiMotorLadrcConfig){60.0f, 15.0f, 150.0f, 1U};
  tuning.shoot.friction_temp_warn_c = 70.0f;
  tuning.shoot.friction_temp_max_c = 85.0f;
  tuning.shoot.dial_temp_warn_c = 70.0f;
  tuning.shoot.dial_temp_max_c = 85.0f;

  RobotBusTxOps bus = {.send_can = DummyCanSend};
  Dt7Init();
  RefereeInit(&g_referee, NULL, NULL);
  PeripheralManagerInit();
  assert(RobotCtrlInit(&g_robot, &ccfg, &gcfg, &scfg, &mmap, &tuning, &bus));
  assert(PeripheralManagerRegister(&g_dt7_object.guard, true));
  assert(PeripheralManagerRegister(&g_referee.guard, false));
  assert(DebugProtocolInit(&s_uart7, &tuning));
}

static void TestCrc16ModbusAndInitGuards(void)
{
  const uint8_t vec[] = "123456789";
  assert(DebugCrc16Modbus(vec, 9U) == 0x4B37U);

  /* Exact E-STOP frame preset in docs/seria_heavy_engineer.seria.json */
  const uint8_t estop_frame[10] = {0xAAU, 0x55U, 0x02U, 0x01U, 0x00U,
                                   0x00U, 0x00U, 0x00U, 0xF3U, 0x2BU};
  assert(DebugCrc16Modbus(estop_frame, 8U) == 0x2BF3U);
  assert(ReadU16Le(&estop_frame[8]) == 0x2BF3U);

  assert(!DebugProtocolInit(NULL, NULL));
  assert(!DebugProtocolInit(&s_usart2, NULL));
  assert(!DebugProtocolInit(&s_usart3, NULL));
  assert(DebugProtocolInit(&s_uart7, NULL));
}

static void TestTelemetryFrameLayoutSanitizationAndGating(void)
{
  SetupRobotAndDebug();

  Bmi088Object imu = {0};
  imu.temperature = 44.5f;

  g_robot.gimbal_active = true;
  g_robot.chassis_power_on = true;
  g_robot.gimbal_power_on = true;
  g_robot.shoot_power_on = false;
  g_robot.friction_ready = true;
  g_robot.dial_jam_locked = true;
  g_robot.imu.valid = true;
  g_robot.imu.chassis_roll = 0.1f;
  g_robot.imu.chassis_pitch = -0.2f;
  g_robot.imu.chassis_yaw_continuous = 1.25f;
  g_robot.imu.chassis_yaw_rate = 0.5f;
  g_robot.yaw_td.x1 = 1.5f;
  g_robot.yaw_torque_cmd = NAN; /* Must be sanitized to 0.0f */
  g_robot.pitch_td.x1 = 0.3f;
  g_robot.pitch_torque_cmd = 0.72f;
  g_robot.kinetics.velocity.vx = 1.2f;
  g_robot.kinetics.velocity.vy = -0.4f;
  g_robot.kinetics.velocity.omega = 2.0f;
  g_robot.last_power_budget_w = 55.0f;
  g_robot.last_chassis_est_power_w = 48.5f;
  g_robot.yaw_est_power_w = 12.25f;
  g_robot.dial_est_power_w = 6.5f;
  g_referee.power_heat_data.buffer_energy = 37U;
  g_robot.last_allocated_currents[0] = 2.0f;
  g_robot.last_allocated_currents[1] = -3.0f;
  g_robot.last_allocated_currents[2] = 1.5f;
  g_robot.last_allocated_currents[3] = -0.5f;
  g_robot.friction_ramp.value = 600.0f;
  g_robot.dial_torque_cmd = INFINITY; /* Must be sanitized to 0.0f */

  /* Mark DT7 & referee online, yaw/pitch/dial/chassis/fric ready, one wheel hot */
  PeripheralGuardFeed(&g_dt7_object.guard, HAL_GetTick());
  PeripheralGuardFeed(&g_referee.guard, HAL_GetTick());
  g_robot.yaw_motor.guard.state = kPeripheralStateEnabled;
  g_robot.pitch_motor.guard.state = kPeripheralStateDisabled;
  g_robot.dial_motor.guard.state = kPeripheralStateEnabled;
  for (uint8_t i = 0U; i < kAppWheelCount; ++i)
  {
    g_robot.chassis_motors[i].guard.state = kPeripheralStateEnabled;
  }
  g_robot.chassis_motors[2].state.temperature = 72.0f;
  g_robot.friction_motors[0].guard.state = kPeripheralStateEnabled;
  g_robot.friction_motors[1].guard.state = kPeripheralStateEnabled;
  g_robot.friction_motors[0].state.omega = 640.0f;
  g_robot.friction_motors[1].state.omega = 635.0f;
  PeripheralManagerEmergencyStopAll();

  DebugTelemetryFrame frame;
  assert(DebugProtocolBuildFrame(&g_robot, &imu, &g_dt7_object, &g_referee,
                                 1234U, &frame));
  assert(frame.head[0] == 0xAAU && frame.head[1] == 0x55U);
  assert(frame.t_ms == 1234U);
  assert(sizeof(DebugTelemetryFrame) == 114U);
  assert(DebugCrc16Modbus((const uint8_t *)&frame, 112U) ==
         ReadU16Le((const uint8_t *)&frame + 112U));

  uint16_t expected_bits = (uint16_t)(
      kDebugStatusActive | kDebugStatusEstop | kDebugStatusRcOk |
      kDebugStatusRefOk | kDebugStatusImuOk | kDebugStatusYawOk |
      kDebugStatusPitchOk | kDebugStatusDialOk | kDebugStatusChassisOk |
      kDebugStatusFricOk | kDebugStatusFricRdy | kDebugStatusDialJam |
      kDebugStatusPwrChassis | kDebugStatusPwrGimbal | kDebugStatusThermalWarn);
  assert(frame.status_bits == expected_bits);
  assert(NearF(frame.yaw_ref, 1.5f, 1e-5f));
  assert(NearF(frame.yaw_fb, 1.25f, 1e-5f));
  assert(NearF(frame.yaw_omega, 0.5f, 1e-5f));
  assert(NearF(frame.yaw_torque, 0.0f, 1e-6f));
  assert(NearF(frame.pitch_ref, 0.3f, 1e-5f));
  assert(NearF(frame.pitch_torque, 0.72f, 1e-5f));
  assert(NearF(frame.imu_roll, 0.1f, 1e-5f));
  assert(NearF(frame.imu_pitch, -0.2f, 1e-5f));
  assert(NearF(frame.imu_yaw, 1.25f, 1e-5f));
  assert(NearF(frame.imu_temp, 44.5f, 1e-5f));
  assert(NearF(frame.vx_cmd, 1.2f, 1e-5f));
  assert(NearF(frame.vy_cmd, -0.4f, 1e-5f));
  assert(NearF(frame.omega_cmd, 2.0f, 1e-5f));
  assert(NearF(frame.power_budget, 55.0f, 1e-5f));
  assert(NearF(frame.chassis_cur_sum, 7.0f, 1e-5f));
  assert(NearF(frame.fric_ref, 600.0f, 1e-5f));
  assert(NearF(frame.fric_l_omega, 640.0f, 1e-5f));
  assert(NearF(frame.fric_r_omega, 635.0f, 1e-5f));
  assert(NearF(frame.dial_torque, 0.0f, 1e-6f));
  assert(NearF(frame.max_temp, 72.0f, 1e-5f));
  assert(NearF(frame.chassis_est_power, 48.5f, 1e-5f));
  assert(NearF(frame.yaw_est_power, 12.25f, 1e-5f));
  assert(NearF(frame.ref_buffer_j, 37.0f, 1e-5f));
  assert(NearF(frame.dial_est_power, 6.5f, 1e-5f));

  /* Period gating: default 20 ms (50 Hz) */
  PeripheralManagerClearEmergencyStop();
  assert(DebugProtocolStepTx(&g_robot, &imu, &g_dt7_object, &g_referee, 100U));
  assert(!DebugProtocolStepTx(&g_robot, &imu, &g_dt7_object, &g_referee,
                              100U + kDebugDefaultTxPeriodMs - 1U));
  assert(DebugProtocolStepTx(&g_robot, &imu, &g_dt7_object, &g_referee,
                             100U + kDebugDefaultTxPeriodMs));

  const uint8_t *tx_data = NULL;
  uint16_t tx_len = 0U;
  HostGetLastUartTx(&tx_data, &tx_len);
  assert(tx_len == sizeof(DebugTelemetryFrame));
  assert(tx_data[0] == 0xAAU && tx_data[1] == 0x55U);
  assert(DebugCrc16Modbus(tx_data, 112U) == ReadU16Le(&tx_data[112]));

  DebugProtocolStats stats;
  DebugProtocolGetStats(&stats);
  assert(stats.tx_frame_count == 2U);
  assert(stats.tx_drop_count == 0U);
}

static void TestRxResyncTuningRangeChecksAndActions(void)
{
  SetupRobotAndDebug();

  /* 1. Noise + bad CRC frame + split valid frame */
  uint8_t bad_frame[10];
  uint8_t good_frame[10];
  BuildCmdFrame(kDebugCmdSetParam, kDebugParamYawPosKp, 22.5f, bad_frame);
  bad_frame[4] ^= 0xFFU;
  BuildCmdFrame(kDebugCmdSetParam, kDebugParamYawPosKp, 22.5f, good_frame);

  uint8_t stream[23];
  stream[0] = 0x12U;
  stream[1] = 0x34U;
  stream[2] = 0xAAU;
  memcpy(&stream[3], bad_frame, 10U);
  memcpy(&stream[13], good_frame, 10U);

  /* Feed in two split chunks */
  DebugProtocolRxCallback(stream, 17U);
  DebugProtocolRxCallback(&stream[17], 6U);
  assert(DebugProtocolProcessRx(&g_robot) == 1U);
  assert(NearF(g_robot.tuning.gimbal.yaw_pos_pid.kp, 22.5f, 1e-5f));
  assert(NearF(g_robot.yaw_pos_pid.kp, 22.5f, 1e-5f));

  DebugProtocolStats stats;
  DebugProtocolGetStats(&stats);
  assert(stats.rx_crc_error_count == 1U);
  assert(stats.rx_frame_count == 1U);

  /* 2. Apply multiple tuning params to live controllers */
  uint8_t cmd[10];
  BuildCmdFrame(kDebugCmdSetParam, kDebugParamPitchKgGravity, 1.15f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  BuildCmdFrame(kDebugCmdSetParam, kDebugParamYawTdR, 210.0f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  BuildCmdFrame(kDebugCmdSetParam, kDebugParamChassisOmega0, 120.0f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  BuildCmdFrame(kDebugCmdSetParam, kDebugParamChassisOmegaC, 30.0f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  BuildCmdFrame(kDebugCmdSetParam, kDebugParamChassisB0, 180.0f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  BuildCmdFrame(kDebugCmdSetParam, kDebugParamFricOmega0, 90.0f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  BuildCmdFrame(kDebugCmdSetParam, kDebugParamFricB0, 220.0f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  BuildCmdFrame(kDebugCmdSetParam, kDebugParamTxPeriodMs, 5.0f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  assert(DebugProtocolProcessRx(&g_robot) == 8U);

  assert(NearF(g_robot.pitch_ff.config.kg_gravity, 1.15f, 1e-5f));
  assert(NearF(g_robot.tuning.gimbal.pitch_gravity_comp.kg_gravity, 1.15f, 1e-5f));
  assert(NearF(g_robot.yaw_td.r, 210.0f, 1e-5f));
  assert(NearF(g_robot.chassis_motors[0].state.ladrc_loop.omega_0, 120.0f, 1e-4f));
  assert(NearF(g_robot.chassis_motors[3].state.ladrc_loop.omega_c, 30.0f, 1e-4f));
  assert(NearF(g_robot.chassis_motors[2].state.ladrc_loop.b0, 180.0f, 1e-4f));
  assert(NearF(g_robot.friction_motors[0].state.ladrc_loop.omega_0, 90.0f, 1e-4f));
  assert(NearF(g_robot.friction_motors[1].state.ladrc_loop.b0, 220.0f, 1e-4f));
  assert(DebugProtocolGetTxPeriodMs() == 5U);

  /* 3. Reject out-of-range and NaN/Inf values */
  BuildCmdFrame(kDebugCmdSetParam, kDebugParamYawPosKp, 999.0f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  BuildCmdFrame(kDebugCmdSetParam, kDebugParamChassisB0, NAN, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  BuildCmdFrame(kDebugCmdSetParam, kDebugParamFricOmega0, INFINITY, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  assert(DebugProtocolProcessRx(&g_robot) == 0U);
  assert(NearF(g_robot.yaw_pos_pid.kp, 22.5f, 1e-5f));
  assert(NearF(g_robot.chassis_motors[0].state.ladrc_loop.b0, 180.0f, 1e-4f));
  DebugProtocolGetStats(&stats);
  assert(stats.rx_invalid_count == 3U);

  /* 4. Actions: E-STOP, Clear E-STOP, Clear Fault, Reset Tuning */
  const uint8_t estop_frame[10] = {0xAAU, 0x55U, 0x02U, 0x01U, 0x00U,
                                   0x00U, 0x00U, 0x00U, 0xF3U, 0x2BU};
  DebugProtocolRxCallback((uint8_t *)estop_frame, 10U);
  assert(DebugProtocolProcessRx(&g_robot) == 1U);
  assert(PeripheralManagerIsEmergencyStopped());

  BuildCmdFrame(kDebugCmdAction, kDebugActionClearEstop, 0.0f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  BuildCmdFrame(kDebugCmdAction, kDebugActionClearFault, 0.0f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  uint32_t seq_before = g_robot.clear_fault_seq;
  assert(DebugProtocolProcessRx(&g_robot) == 2U);
  assert(!PeripheralManagerIsEmergencyStopped());
  assert(g_robot.clear_fault_seq == seq_before + 1U);

  BuildCmdFrame(kDebugCmdAction, kDebugActionResetTuning, 0.0f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  assert(DebugProtocolProcessRx(&g_robot) == 1U);
  assert(NearF(g_robot.yaw_pos_pid.kp, 12.0f, 1e-5f));
  assert(NearF(g_robot.pitch_ff.config.kg_gravity, 0.8f, 1e-5f));
  assert(NearF(g_robot.tuning.gimbal.pitch_gravity_comp.kg_gravity, 0.8f, 1e-5f));
  assert(NearF(g_robot.yaw_td.r, 150.0f, 1e-5f));
  assert(NearF(g_robot.chassis_motors[0].state.ladrc_loop.omega_0, 80.0f, 1e-4f));
  assert(NearF(g_robot.chassis_motors[0].state.ladrc_loop.b0, 100.0f, 1e-4f));
  assert(NearF(g_robot.friction_motors[0].state.ladrc_loop.b0, 150.0f, 1e-4f));
  assert(DebugProtocolGetTxPeriodMs() == kDebugDefaultTxPeriodMs);

  /* 5. Gimbal LADRC tuning, excite_amp bounds, and safety-gated step excitations */
  BuildCmdFrame(kDebugCmdSetParam, kDebugParamYawVelOmega0, 95.0f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  BuildCmdFrame(kDebugCmdSetParam, kDebugParamYawVelOmegaC, 22.0f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  BuildCmdFrame(kDebugCmdSetParam, kDebugParamYawVelB0, 35.0f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  BuildCmdFrame(kDebugCmdSetParam, kDebugParamPitchVelOmega0, 85.0f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  BuildCmdFrame(kDebugCmdSetParam, kDebugParamPitchVelOmegaC, 18.0f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  BuildCmdFrame(kDebugCmdSetParam, kDebugParamPitchVelB0, 30.0f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  BuildCmdFrame(kDebugCmdSetParam, kDebugParamExciteAmp, 0.25f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  assert(DebugProtocolProcessRx(&g_robot) == 7U);
  assert(NearF(g_robot.yaw_vel_ladrc.omega_0, 95.0f, 1e-4f));
  assert(NearF(g_robot.yaw_vel_ladrc.omega_c, 22.0f, 1e-4f));
  assert(NearF(g_robot.yaw_vel_ladrc.b0, 35.0f, 1e-4f));
  assert(NearF(g_robot.pitch_vel_ladrc.omega_0, 85.0f, 1e-4f));
  assert(NearF(g_robot.pitch_vel_ladrc.omega_c, 18.0f, 1e-4f));
  assert(NearF(g_robot.pitch_vel_ladrc.b0, 30.0f, 1e-4f));
  assert(NearF(DebugProtocolGetExciteAmp(), 0.25f, 1e-5f));

  /* Out-of-range excite_amp rejected */
  BuildCmdFrame(kDebugCmdSetParam, kDebugParamExciteAmp, 0.8f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  assert(DebugProtocolProcessRx(&g_robot) == 0U);
  assert(NearF(DebugProtocolGetExciteAmp(), 0.25f, 1e-5f));

  /* Step excitation rejected when gimbal is inactive or E-stopped */
  g_robot.gimbal_active = false;
  BuildCmdFrame(kDebugCmdAction, kDebugActionStepYaw, 0.0f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  assert(DebugProtocolProcessRx(&g_robot) == 0U);

  /* Active gimbal: alternating step + pitch soft-limit clamp + cancel */
  g_robot.gimbal_active = true;
  g_robot.yaw_target = 0.0f;
  g_robot.pitch_target = 0.40f;
  BuildCmdFrame(kDebugCmdAction, kDebugActionStepYaw, 0.0f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  BuildCmdFrame(kDebugCmdAction, kDebugActionStepPitch, 0.0f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  assert(DebugProtocolProcessRx(&g_robot) == 2U);
  assert(NearF(g_robot.yaw_target, 0.25f, 1e-5f));
  assert(NearF(g_robot.pitch_target, 0.50f, 1e-5f)); /* clamped to pitch_max */

  BuildCmdFrame(kDebugCmdAction, kDebugActionStepYaw, 0.0f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  assert(DebugProtocolProcessRx(&g_robot) == 1U);
  assert(NearF(g_robot.yaw_target, 0.0f, 1e-5f));

  BuildCmdFrame(kDebugCmdAction, kDebugActionCancelStep, 0.0f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  BuildCmdFrame(kDebugCmdAction, kDebugActionResetTuning, 0.0f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  assert(DebugProtocolProcessRx(&g_robot) == 2U);
  assert(NearF(g_robot.yaw_vel_ladrc.omega_0, 60.0f, 1e-4f));
  assert(NearF(g_robot.yaw_vel_ladrc.b0, 25.0f, 1e-4f));
  assert(NearF(g_robot.pitch_vel_ladrc.omega_c, 14.0f, 1e-4f));
  assert(NearF(DebugProtocolGetExciteAmp(), 0.15f, 1e-5f));

  /* 6. Pitch ka_acc & gravity_zero sync to pitch_gravity_comp, range check & reset */
  BuildCmdFrame(kDebugCmdSetParam, kDebugParamPitchKaAcc, 0.055f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  BuildCmdFrame(kDebugCmdSetParam, kDebugParamPitchGravityZero, 0.12f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  assert(DebugProtocolProcessRx(&g_robot) == 2U);
  assert(NearF(g_robot.pitch_ff.config.ka_acc, 0.055f, 1e-5f));
  assert(NearF(g_robot.tuning.gimbal.pitch_gravity_comp.com_phase_rad, 0.12f, 1e-5f));

  BuildCmdFrame(kDebugCmdSetParam, kDebugParamPitchKaAcc, 0.25f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  assert(DebugProtocolProcessRx(&g_robot) == 0U);
  assert(NearF(g_robot.pitch_ff.config.ka_acc, 0.055f, 1e-5f));

  BuildCmdFrame(kDebugCmdAction, kDebugActionResetTuning, 0.0f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  assert(DebugProtocolProcessRx(&g_robot) == 1U);
  assert(NearF(g_robot.pitch_ff.config.ka_acc, 0.035f, 1e-5f));
  assert(NearF(g_robot.tuning.gimbal.pitch_gravity_comp.com_phase_rad, 0.0f, 1e-5f));

  /* 7. Yaw MIT kd param (0x1D) range check, reset & disabled-only 0xFE action (0x08) */
  BuildCmdFrame(kDebugCmdSetParam, kDebugParamYawMitKd, 0.35f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  assert(DebugProtocolProcessRx(&g_robot) == 1U);
  assert(NearF(g_robot.tuning.gimbal.yaw_mit_kd, 0.35f, 1e-5f));

  BuildCmdFrame(kDebugCmdSetParam, kDebugParamYawMitKd, 2.5f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  assert(DebugProtocolProcessRx(&g_robot) == 0U);
  assert(NearF(g_robot.tuning.gimbal.yaw_mit_kd, 0.35f, 1e-5f));

  BuildCmdFrame(kDebugCmdAction, kDebugActionResetTuning, 0.0f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  assert(DebugProtocolProcessRx(&g_robot) == 1U);
  assert(NearF(g_robot.tuning.gimbal.yaw_mit_kd, 0.0f, 1e-5f));

  g_robot.yaw_active = true;
  g_robot.yaw_motor.guard.state = kPeripheralStateEnabled;
  BuildCmdFrame(kDebugCmdAction, kDebugActionSaveYawHwZero, 0.0f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  assert(DebugProtocolProcessRx(&g_robot) == 0U);
  assert(!g_robot.yaw_save_hw_zero_req);

  g_robot.yaw_active = false;
  g_robot.yaw_motor.guard.state = kPeripheralStateDisabled;
  g_robot.yaw_target = 0.75f;
  BuildCmdFrame(kDebugCmdAction, kDebugActionSaveYawHwZero, 0.0f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  assert(DebugProtocolProcessRx(&g_robot) == 1U);
  assert(g_robot.yaw_save_hw_zero_req);
  assert(NearF(g_robot.yaw_target, 0.0f, 1e-6f));

  /* 8. Yaw torque max (0x1E), chassis limits (0x1F/0x20), follow Kd (0x21) */
  BuildCmdFrame(kDebugCmdSetParam, kDebugParamYawTorqueMax, 4.5f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  BuildCmdFrame(kDebugCmdSetParam, kDebugParamChassisMaxSpeed, 2.5f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  BuildCmdFrame(kDebugCmdSetParam, kDebugParamChassisMaxOmega, 5.0f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  BuildCmdFrame(kDebugCmdSetParam, kDebugParamFollowKd, 0.4f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  assert(DebugProtocolProcessRx(&g_robot) == 4U);
  assert(NearF(g_robot.tuning.gimbal.yaw_torque_max, 4.5f, 1e-5f));
  assert(NearF(g_robot.yaw_vel_pid.output_max, 4.5f, 1e-5f));
  assert(NearF(g_robot.chassis_cfg.max_speed, 2.5f, 1e-5f));
  assert(NearF(g_robot.chassis_cfg.max_omega, 5.0f, 1e-5f));
  assert(NearF(g_robot.follow_pid.kd, 0.4f, 1e-5f));

  /* Out-of-range checks */
  BuildCmdFrame(kDebugCmdSetParam, kDebugParamYawTorqueMax, 9.0f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  BuildCmdFrame(kDebugCmdSetParam, kDebugParamChassisMaxSpeed, 5.0f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  BuildCmdFrame(kDebugCmdSetParam, kDebugParamChassisMaxOmega, 0.1f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  BuildCmdFrame(kDebugCmdSetParam, kDebugParamFollowKd, 3.0f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  assert(DebugProtocolProcessRx(&g_robot) == 0U);
  assert(NearF(g_robot.tuning.gimbal.yaw_torque_max, 4.5f, 1e-5f));
  assert(NearF(g_robot.chassis_cfg.max_speed, 2.5f, 1e-5f));
  assert(NearF(g_robot.chassis_cfg.max_omega, 5.0f, 1e-5f));
  assert(NearF(g_robot.follow_pid.kd, 0.4f, 1e-5f));

  /* Reset restores all 4 parameters */
  BuildCmdFrame(kDebugCmdAction, kDebugActionResetTuning, 0.0f, cmd);
  DebugProtocolRxCallback(cmd, 10U);
  assert(DebugProtocolProcessRx(&g_robot) == 1U);
  assert(NearF(g_robot.tuning.gimbal.yaw_torque_max, 0.0f, 1e-5f));
  assert(NearF(g_robot.yaw_vel_pid.output_max, 6.0f, 1e-5f));
  assert(NearF(g_robot.chassis_cfg.max_speed, 3.0f, 1e-5f));
  assert(NearF(g_robot.chassis_cfg.max_omega, 6.0f, 1e-5f));
  assert(NearF(g_robot.follow_pid.kd, 0.0f, 1e-5f));
}

int main(void)
{
  TestCrc16ModbusAndInitGuards();
  TestTelemetryFrameLayoutSanitizationAndGating();
  TestRxResyncTuningRangeChecksAndActions();
  return 0;
}
