#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "alg_conversion.h"
#include "alg_crc.h"
#include "app_config.h"
#include "app_referee.h"
#include "app_robot_ctrl.h"
#include "app_task.h"
#include "dev_bmi088.h"
#include "dev_dji_dt7.h"
#include "dev_peripheral.h"
#include "stm32h7xx_hal.h"

const AppTaskConfig g_app_task_config = {
    .manager_period_ms = 10U,
    .gimbal_period_ms = 1U,
    .chassis_period_ms = 1U,
    .shoot_period_ms = 1U,
};

static bool NearF(float a, float b, float tol)
{
  return fabsf(a - b) <= tol;
}

typedef struct
{
  uint32_t std_id;
  uint8_t data[8];
  uint32_t count;
} CanMailbox;

typedef struct
{
  CanMailbox chassis_group;
  CanMailbox dm_yaw;
  CanMailbox dm_pitch;
  CanMailbox friction_group;
  CanMailbox dm_dial;
} TestCanBus;

static FDCAN_HandleTypeDef s_fdcan1 = {.Instance = 1U};
static FDCAN_HandleTypeDef s_fdcan2 = {.Instance = 2U};
static FDCAN_HandleTypeDef s_fdcan3 = {.Instance = 3U};
static TestCanBus s_can_log;

static bool TestCanSend(void *bus, uint32_t std_id, const uint8_t data[8])
{
  CanMailbox *dst = NULL;
  if (bus == &s_fdcan1 && std_id == 0x200U)
  {
    dst = &s_can_log.chassis_group;
  }
  else if (bus == &s_fdcan2 && std_id == 0x001U)
  {
    dst = &s_can_log.dm_yaw;
  }
  else if (bus == &s_fdcan3 && std_id == 0x002U)
  {
    dst = &s_can_log.dm_pitch;
  }
  else if (bus == &s_fdcan3 && std_id == 0x200U)
  {
    dst = &s_can_log.friction_group;
  }
  else if (bus == &s_fdcan1 && std_id == 0x003U)
  {
    dst = &s_can_log.dm_dial;
  }
  else
  {
    /* Any unexpected (bus, std_id) combination violates the CAN topology */
    assert(false);
  }
  if (dst != NULL)
  {
    dst->std_id = std_id;
    memcpy(dst->data, data, 8U);
    dst->count++;
  }
  return true;
}

static void BuildDt7Frame(int16_t ch0_off, int16_t ch1_off, int16_t ch2_off,
                          int16_t ch3_off, uint8_t sw1, uint8_t sw2,
                          int16_t wheel_off, int16_t mx, int16_t my, uint8_t ml,
                          uint8_t mr, uint16_t keys, uint8_t out[18])
{
  uint16_t ch0 = (uint16_t)(ch0_off + kRcChValueOffset);
  uint16_t ch1 = (uint16_t)(ch1_off + kRcChValueOffset);
  uint16_t ch2 = (uint16_t)(ch2_off + kRcChValueOffset);
  uint16_t ch3 = (uint16_t)(ch3_off + kRcChValueOffset);
  uint16_t wheel = (uint16_t)(wheel_off + kRcChValueOffset);

  out[0] = (uint8_t)(ch0 & 0xFFU);
  out[1] = (uint8_t)(((ch0 >> 8) & 0x07U) | ((ch1 & 0x1FU) << 3));
  out[2] = (uint8_t)(((ch1 >> 5) & 0x3FU) | ((ch2 & 0x03U) << 6));
  out[3] = (uint8_t)((ch2 >> 2) & 0xFFU);
  out[4] = (uint8_t)(((ch2 >> 10) & 0x01U) | ((ch3 & 0x7FU) << 1));
  out[5] = (uint8_t)(((ch3 >> 7) & 0x0FU) | ((sw2 & 0x03U) << 4) |
                     ((sw1 & 0x03U) << 6));
  out[6] = (uint8_t)((uint16_t)mx & 0xFFU);
  out[7] = (uint8_t)((uint16_t)mx >> 8);
  out[8] = (uint8_t)((uint16_t)my & 0xFFU);
  out[9] = (uint8_t)((uint16_t)my >> 8);
  out[10] = 0U;
  out[11] = 0U;
  out[12] = ml;
  out[13] = mr;
  out[14] = (uint8_t)(keys & 0xFFU);
  out[15] = (uint8_t)(keys >> 8);
  out[16] = (uint8_t)(wheel & 0xFFU);
  out[17] = (uint8_t)(wheel >> 8);
}

static void FeedDt7(int16_t ch0, int16_t ch1, int16_t ch2, int16_t ch3,
                    uint8_t sw1, uint8_t sw2, int16_t wheel, int16_t mx,
                    int16_t my, uint8_t ml, uint8_t mr, uint16_t keys)
{
  uint8_t frame[18];
  BuildDt7Frame(ch0, ch1, ch2, ch3, sw1, sw2, wheel, mx, my, ml, mr, keys,
                frame);
  Dt7RxCallback(frame, 18U);
}

static void BuildDjiRxFrame(uint16_t encoder, int16_t rpm, int16_t current_u,
                            uint8_t temp, uint8_t rx[8])
{
  rx[0] = (uint8_t)(encoder >> 8);
  rx[1] = (uint8_t)(encoder & 0xFFU);
  rx[2] = (uint8_t)((uint16_t)rpm >> 8);
  rx[3] = (uint8_t)((uint16_t)rpm & 0xFFU);
  rx[4] = (uint8_t)((uint16_t)current_u >> 8);
  rx[5] = (uint8_t)((uint16_t)current_u & 0xFFU);
  rx[6] = temp;
  rx[7] = 0U;
}

static void BuildDmRxFrameWithTemp(uint8_t id, uint8_t err, float pos,
                                   float vel, float torque, uint8_t temp_mos,
                                   uint8_t temp_rotor, uint8_t rx[8])
{
  float pmax = kDmMotorPositionMax;
  float vmax = kDmMotorVelocityMax;
  float tmax = kDmMotorTorqueMax;
  uint16_t p_u = (uint16_t)((pos + pmax) * 65535.0f / (2.0f * pmax) + 0.5f);
  uint16_t v_u = (uint16_t)((vel + vmax) * 4095.0f / (2.0f * vmax) + 0.5f);
  uint16_t t_u = (uint16_t)((torque + tmax) * 4095.0f / (2.0f * tmax) + 0.5f);

  rx[0] = (uint8_t)(((err & 0x0FU) << 4) | (id & 0x0FU));
  rx[1] = (uint8_t)(p_u >> 8);
  rx[2] = (uint8_t)(p_u & 0xFFU);
  rx[3] = (uint8_t)(v_u >> 4);
  rx[4] = (uint8_t)(((v_u & 0x0FU) << 4) | (t_u >> 8));
  rx[5] = (uint8_t)(t_u & 0xFFU);
  rx[6] = temp_mos;
  rx[7] = temp_rotor;
}

static void BuildDmRxFrame(uint8_t id, uint8_t err, float pos, float vel,
                           float torque, uint8_t rx[8])
{
  BuildDmRxFrameWithTemp(id, err, pos, vel, torque, 35U, 40U, rx);
}

static void FeedRefereePacket(uint16_t cmd_id, const void *payload,
                              uint16_t payload_len)
{
  uint8_t buf[128] = {0};
  uint16_t frame_len = 0U;
  assert(RefereePackFrame(&g_referee, cmd_id, (const uint8_t *)payload,
                          payload_len, buf, sizeof(buf), &frame_len));
  RefereeRxCallback(&g_referee, buf, frame_len);
}

static float DecodeMitTorque(const uint8_t data[8])
{
  uint16_t t_u = (uint16_t)(((uint16_t)(data[6] & 0x0FU) << 8) | data[7]);
  return ((float)t_u * (2.0f * kDmMotorTorqueMax) / 4095.0f) - kDmMotorTorqueMax;
}

static bool IsDmSpecialCmd(const uint8_t data[8], uint8_t cmd)
{
  for (int i = 0; i < 7; ++i)
  {
    if (data[i] != 0xFFU)
    {
      return false;
    }
  }
  return data[7] == cmd;
}

static int16_t DecodeDjiSlot(const uint8_t data[8], uint8_t slot)
{
  return (int16_t)(((uint16_t)data[2U * slot] << 8) | data[2U * slot + 1U]);
}

static void MakeDefaultTestConfigs(AppChassisConfig *chassis,
                                   AppGimbalConfig *gimbal,
                                   AppShootConfig *shoot,
                                   AppRobotMotorMap *map,
                                   AppRobotTuningConfig *tuning)
{
  *chassis = (AppChassisConfig){
      .type = kMecanumWheel,
      .params = {0.22f, 0.22f},
      .wheel_radius = 0.0762f,
      .max_speed = 3.0f,
      .max_omega = 6.0f,
  };
  *gimbal = (AppGimbalConfig){
      .yaw_min = 0.0f,
      .yaw_max = 0.0f,
      .pitch_min = -0.35f,
      .pitch_max = 0.50f,
  };
  *shoot = (AppShootConfig){
      .friction_omega = 650.0f,
      .feed_angle = (2.0f * (float)M_PI) / 8.0f,
      .max_frequency = 12.0f,
  };

  const float m3508_ratio = 3591.0f / 187.0f;
  *map = (AppRobotMotorMap){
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

  memset(tuning, 0, sizeof(*tuning));
  tuning->chassis.wheel_ladrc = (DjiMotorLadrcConfig){80.0f, 20.0f, 100.0f, 1U};
  tuning->chassis.follow_pid = (PidConfig){
      .kp = 4.5f,
      .ki = 0.0f,
      .kd = 0.1f,
      .sampling_time = 0.001f,
      .inv_dt = 1000.0f,
      .is_derivativeonfeedback_enabled = true,
      .is_antiwindup_enabled = true,
      .output_max = 6.0f,
      .integral_max = 0.5f,
      .is_deadband_enabled = true,
      .deadband_threshold = 0.03f,
  };
  tuning->chassis.vx_rise_rate = 100.0f;
  tuning->chassis.vx_fall_rate = 100.0f;
  tuning->chassis.vy_rise_rate = 100.0f;
  tuning->chassis.vy_fall_rate = 100.0f;
  tuning->chassis.omega_rise_rate = 200.0f;
  tuning->chassis.omega_fall_rate = 200.0f;
  tuning->chassis.spin_omega = 5.5f;
  tuning->chassis.spin_phase_lead_s = 0.025f;
  tuning->chassis.max_wheel_rotor_omega = 800.0f;
  tuning->chassis.motor_temp_warn_c = 70.0f;
  tuning->chassis.motor_temp_max_c = 85.0f;
  tuning->chassis.motor_power_model =
      (PowerMotorModel){0.20f, 0.015622f, 1.5e-5f, 1.2f};
  PowerBudgetConfigInit(&tuning->chassis.power_budget);
  tuning->chassis.fallback_power_limit = 60.0f;
  tuning->chassis.fallback_buffer_energy = 60.0f;

  tuning->gimbal.yaw_pos_pid = (PidConfig){
      .kp = 12.0f,
      .sampling_time = 0.001f,
      .inv_dt = 1000.0f,
      .is_derivativeonfeedback_enabled = true,
      .is_antiwindup_enabled = true,
      .output_max = 15.0f,
  };
  tuning->gimbal.yaw_vel_pid = (PidConfig){
      .kp = 0.6f,
      .ki = 2.0f,
      .sampling_time = 0.001f,
      .inv_dt = 1000.0f,
      .is_derivativeonfeedback_enabled = true,
      .is_antiwindup_enabled = true,
      .output_max = 6.0f,
      .integral_max = 2.0f,
  };
  tuning->gimbal.yaw_ff = (GimbalFeedforwardConfig){
      .enabled = true,
      .enable_velocity_ff = true,
      .kv_vel = 0.9f,
      .omega_ff_limit = 15.0f,
      .lpf_cutoff_hz = 0.0f,
  };
  tuning->gimbal.yaw_td_r = 150.0f;
  tuning->gimbal.yaw_td_h = 0.015f;
  tuning->gimbal.use_ladrc_vel_loop = true;
  tuning->gimbal.yaw_vel_ladrc =
      (DjiMotorLadrcConfig){60.0f, 15.0f, 25.0f, 1U};
  tuning->gimbal.pitch_vel_ladrc =
      (DjiMotorLadrcConfig){60.0f, 14.0f, 25.0f, 1U};
  tuning->gimbal.yaw_torque_max = 6.0f;
  tuning->gimbal.use_imu_yaw_comp = true;
  tuning->gimbal.yaw_powered_by_chassis = true;
  tuning->gimbal.yaw_power_model =
      (PowerMotorModel){1.15f, 1.0f, 0.025f, 1.5f};

  tuning->gimbal.pitch_pos_pid = (PidConfig){
      .kp = 14.0f,
      .sampling_time = 0.001f,
      .inv_dt = 1000.0f,
      .is_derivativeonfeedback_enabled = true,
      .is_antiwindup_enabled = true,
      .output_max = 12.0f,
  };
  tuning->gimbal.pitch_vel_pid = (PidConfig){
      .kp = 0.55f,
      .ki = 2.5f,
      .sampling_time = 0.001f,
      .inv_dt = 1000.0f,
      .is_derivativeonfeedback_enabled = true,
      .is_antiwindup_enabled = true,
      .output_max = 6.0f,
      .integral_max = 3.0f,
  };
  tuning->gimbal.pitch_ff = (GimbalFeedforwardConfig){
      .enabled = true,
      .enable_velocity_ff = true,
      .enable_gravity_ff = true,
      .kv_vel = 0.85f,
      .kg_gravity = 0.8f,
      .gravity_zero_angle = 0.0f,
      .omega_ff_limit = 12.0f,
      .output_ff_limit = 4.0f,
  };
  tuning->gimbal.pitch_td_r = 120.0f;
  tuning->gimbal.pitch_td_h = 0.015f;
  tuning->gimbal.pitch_torque_max = 6.0f;
  tuning->gimbal.use_imu_pitch_gravity_comp = true;
  tuning->gimbal.dm_temp_warn_c = 70.0f;
  tuning->gimbal.dm_temp_max_c = 85.0f;
  tuning->gimbal.dm_probe_period_ms = 50U;
  tuning->gimbal.dm_enable_retry_ms = 50U;
  tuning->gimbal.dm_clear_err_retry_ms = 100U;
  tuning->gimbal.dm_safe_disable_period_ms = 20U;

  tuning->shoot.friction_ladrc =
      (DjiMotorLadrcConfig){60.0f, 15.0f, 150.0f, 1U};
  tuning->shoot.friction_ramp_rise_rate = 5000.0f;
  tuning->shoot.friction_ramp_fall_rate = 5000.0f;
  tuning->shoot.friction_ready_tolerance = 30.0f;
  tuning->shoot.friction_min_fire_omega = 100.0f;
  tuning->shoot.dial_pos_pid = (PidConfig){
      .kp = 10.0f,
      .sampling_time = 0.001f,
      .inv_dt = 1000.0f,
      .is_derivativeonfeedback_enabled = true,
      .is_antiwindup_enabled = true,
      .output_max = 15.0f,
  };
  tuning->shoot.dial_vel_pid = (PidConfig){
      .kp = 0.5f,
      .ki = 2.0f,
      .sampling_time = 0.001f,
      .inv_dt = 1000.0f,
      .is_derivativeonfeedback_enabled = true,
      .is_antiwindup_enabled = true,
      .output_max = 6.0f,
      .integral_max = 2.0f,
  };
  tuning->shoot.dial_torque_max = 6.0f;
  tuning->shoot.dial_shot_duration_s = 0.0f;
  tuning->shoot.dial_powered_by_chassis = true;
  tuning->shoot.dial_power_model =
      (PowerMotorModel){1.15f, 1.0f, 0.025f, 1.5f};
  tuning->shoot.jam_angle_err_rad = 0.15f;
  tuning->shoot.jam_omega_thresh = 0.3f;
  tuning->shoot.jam_torque_thresh = 3.5f;
  tuning->shoot.jam_detect_ms = 150U;
  tuning->shoot.unjam_reverse_angle = 0.4f;
  tuning->shoot.unjam_duration_ms = 200U;
  tuning->shoot.single_fire_window_ms = 100U;
  tuning->shoot.jam_max_retries = 3U;
  tuning->shoot.friction_temp_warn_c = 70.0f;
  tuning->shoot.friction_temp_max_c = 85.0f;
  tuning->shoot.dial_temp_warn_c = 70.0f;
  tuning->shoot.dial_temp_max_c = 85.0f;
  tuning->shoot.is_42mm_shooter = true;
  tuning->shoot.heat_margin = 100U;
  tuning->shoot.allow_fire_without_referee = true;

  tuning->input = (AppInputConfig){
      .stick_deadband = 15,
      .stick_full_scale = 660.0f,
      .rc_yaw_rate_max = 3.5f,
      .rc_pitch_rate_max = 2.0f,
      .mouse_yaw_sens = 0.001f,
      .mouse_pitch_sens = 0.001f,
      .mouse_pitch_dir = -1.0f,
      .mouse_precision_scale = 0.4f,
      .kb_normal_speed_scale = 0.7f,
      .kb_boost_speed_scale = 1.0f,
      .kb_slow_speed_scale = 0.35f,
      .burst_hold_ms = 250U,
      .wheel_spin_threshold = 300,
      .enable_keymouse = true,
      .enable_spin = true,
  };
  tuning->vision = (AppVisionControlConfig){
      .enabled = true,
      .allow_auto_fire = true,
      .default_bullet_speed = 15.5f,
      .max_extrapolate_s = 0.015f,
      .tx_period_ms = 2U,
      .max_yaw_accel_ff = 60.0f,
      .max_pitch_accel_ff = 40.0f,
  };
}

static RobotSystem g_test_robot;

static void SetupRobot(void)
{
  HostResetEnv();
  PeripheralManagerReset();
  AppTaskResetBindings();
  memset(&s_can_log, 0, sizeof(s_can_log));

  AppChassisConfig ccfg;
  AppGimbalConfig gcfg;
  AppShootConfig scfg;
  AppRobotMotorMap mmap;
  AppRobotTuningConfig tuning;
  MakeDefaultTestConfigs(&ccfg, &gcfg, &scfg, &mmap, &tuning);

  RobotBusTxOps bus = {
      .send_can = TestCanSend,
  };

  Dt7Init();
  RefereeInit(&g_referee, NULL, NULL);
  PeripheralManagerInit();
  assert(RobotCtrlInit(&g_test_robot, &ccfg, &gcfg, &scfg, &mmap, &tuning, &bus));
  assert(PeripheralManagerRegister(&g_dt7_object.guard, true));
  assert(PeripheralManagerRegister(&g_referee.guard, false));
}

static void FeedAllMotorsNormal(float chassis_rpm, float yaw_pos, float pitch_pos,
                                float fric_rpm, float dial_pos, float dial_vel)
{
  uint8_t rx[8];
  BuildDjiRxFrame(0U, (int16_t)chassis_rpm, 0, 30U, rx);
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan1, 0x201U, rx);
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan1, 0x202U, rx);
  BuildDjiRxFrame(0U, (int16_t)(-chassis_rpm), 0, 30U, rx);
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan1, 0x203U, rx);
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan1, 0x204U, rx);

  BuildDmRxFrame(0x01U, 1U, yaw_pos, 0.0f, 0.0f, rx);
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan2, 0x11U, rx);
  BuildDmRxFrame(0x02U, 1U, pitch_pos, 0.0f, 0.0f, rx);
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan3, 0x12U, rx);

  BuildDjiRxFrame(0U, (int16_t)fric_rpm, 0, 30U, rx);
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan3, 0x201U, rx);
  BuildDjiRxFrame(0U, (int16_t)(-fric_rpm), 0, 30U, rx);
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan3, 0x202U, rx);

  BuildDmRxFrame(0x03U, 1U, dial_pos, dial_vel, 0.0f, rx);
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan1, 0x13U, rx);
}

static void TestSafeStartupAndRcOffline(void)
{
  SetupRobot();

  /* Before first RC frame (Probing at t=10ms): mode must be safe and outputs zero/0xFD */
  HostSetTick(10U);
  FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  assert(g_test_robot.input.master_mode == kRobotModeSafe);

  /* After >100ms timeout without RC frame, critical DT7 goes Offline -> EmergencyStop active */
  HostSetTick(105U);
  FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  assert(PeripheralManagerIsEmergencyStopped());

  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  RobotCtrlStepChassis(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());

  /* All DJI CAN frames must be zero, DM4310s must receive 0xFD disable */
  for (uint8_t s = 0U; s < 4U; ++s)
  {
    assert(DecodeDjiSlot(s_can_log.chassis_group.data, s) == 0);
  }
  assert(DecodeDjiSlot(s_can_log.friction_group.data, 0U) == 0);
  assert(DecodeDjiSlot(s_can_log.friction_group.data, 1U) == 0);
  assert(IsDmSpecialCmd(s_can_log.dm_yaw.data, kDmMotorCommandDisable));
  assert(IsDmSpecialCmd(s_can_log.dm_pitch.data, kDmMotorCommandDisable));
  assert(IsDmSpecialCmd(s_can_log.dm_dial.data, kDmMotorCommandDisable));
}

static void TestDm4310LifecycleAndPitchGravityFf(void)
{
  SetupRobot();

  /* Step 1: Uninit DM4310 receives 0xFD probe */
  HostSetTick(100U);
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  assert(!PeripheralManagerIsEmergencyStopped());

  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  assert(IsDmSpecialCmd(s_can_log.dm_yaw.data, kDmMotorCommandDisable));
  assert(IsDmSpecialCmd(s_can_log.dm_pitch.data, kDmMotorCommandDisable));

  /* Step 2: DM4310 replies (error=0 disabled -> Ready), next cycle sends 0xFC Enable */
  HostAdvanceTick(60U);
  uint8_t dm_rx[8];
  BuildDmRxFrame(0x01U, 0U, 0.0f, 0.0f, 0.0f, dm_rx);
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan2, 0x11U, dm_rx);
  BuildDmRxFrame(0x02U, 0U, 0.0f, 0.0f, 0.0f, dm_rx);
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan3, 0x12U, dm_rx);

  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  assert(IsDmSpecialCmd(s_can_log.dm_yaw.data, kDmMotorCommandEnable));
  assert(IsDmSpecialCmd(s_can_log.dm_pitch.data, kDmMotorCommandEnable));

  /* Step 3: Motor confirms enabled (error=1) -> MIT pure torque (kp=0, kd=0, Pitch FF = 0.8 Nm) */
  HostAdvanceTick(5U);
  BuildDmRxFrame(0x01U, 1U, 0.0f, 0.0f, 0.0f, dm_rx);
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan2, 0x11U, dm_rx);
  BuildDmRxFrame(0x02U, 1U, 0.0f, 0.0f, 0.0f, dm_rx);
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan3, 0x12U, dm_rx);

  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  float pitch_torque = DecodeMitTorque(s_can_log.dm_pitch.data);
  assert(NearF(pitch_torque, 0.8f, 0.02f));
  /* Verify kp == 0 and kd == 0 in packed MIT bytes */
  uint16_t kp_u = (uint16_t)(((uint16_t)(s_can_log.dm_pitch.data[3] & 0x0FU) << 8) |
                             s_can_log.dm_pitch.data[4]);
  uint16_t kd_u = (uint16_t)(((uint16_t)s_can_log.dm_pitch.data[5] << 4) |
                             (s_can_log.dm_pitch.data[6] >> 4));
  assert(kp_u == 0U && kd_u == 0U);

  /* Step 4: Motor fault (0x0A) -> torque zeroed and 0xFB clear error emitted */
  HostAdvanceTick(10U);
  BuildDmRxFrame(0x02U, 0x0AU, 0.0f, 0.0f, 0.0f, dm_rx);
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan3, 0x12U, dm_rx);
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  assert(g_test_robot.pitch_motor.guard.state == kPeripheralStateFault);
  assert(NearF(g_test_robot.pitch_torque_cmd, 0.0f, 1e-6f));
  assert(IsDmSpecialCmd(s_can_log.dm_pitch.data, kDmMotorCommandClearError));
}

static void TestChassisKinematicsLadrcAndPowerLimit(void)
{
  SetupRobot();

  /* Gimbal yaw_rel = +pi/2: forward in gimbal frame (+vx_gimbal) must map to +vy in chassis frame */
  HostSetTick(100U);
  FeedAllMotorsNormal(0.0f, (float)M_PI / 2.0f, 0.0f, 0.0f, 0.0f, 0.0f);
  FeedDt7(0, 0, 0, 660, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);

  RefereeGameRobotState rstate = {.chassis_power_limit = 50U};
  RefereePowerHeatData pheat = {.buffer_energy = 10U};
  FeedRefereePacket(kRefereeCmdGameRobotState, &rstate, sizeof(rstate));
  FeedRefereePacket(kRefereeCmdPowerHeatData, &pheat, sizeof(pheat));

  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());

  /* Set KB Separate mode to isolate pure vx_gimbal -> vy_chassis rotation */
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwUp, 0, 0, 0, 0, 0, kKeyPressedOffsetE);
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  for (int step = 0; step < 25; ++step)
  {
    HostAdvanceTick(1U);
    FeedAllMotorsNormal(0.0f, (float)M_PI / 2.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwUp, 0, 0, 0, 0, 0, kKeyPressedOffsetW);
    RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
    RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
    RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
    RobotCtrlStepChassis(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  }

  assert(g_test_robot.kinetics.velocity.vy > 1.5f);
  assert(NearF(g_test_robot.kinetics.velocity.vx, 0.0f, 0.05f));

  /* Verify mecanum +vy wheel sign: LF(-), LB(+), RB(-), RF(+) */
  assert(g_test_robot.kinetics.state.wheel_speed[kAppWheelLf] < -1.0f);
  assert(g_test_robot.kinetics.state.wheel_speed[kAppWheelLb] > 1.0f);
  assert(g_test_robot.kinetics.state.wheel_speed[kAppWheelRb] < -1.0f);
  assert(g_test_robot.kinetics.state.wheel_speed[kAppWheelRf] > 1.0f);

  /* Verify power allocation never exceeds budget */
  PowerMotorModel models[4];
  float omegas[4];
  for (int i = 0; i < 4; ++i)
  {
    models[i] = g_test_robot.tuning.chassis.motor_power_model;
    omegas[i] = g_test_robot.chassis_motors[i].state.omega;
  }
  float p_est = PowerEstimateTotal(models, g_test_robot.last_allocated_currents,
                                   omegas, 4U);
  assert(p_est <= g_test_robot.last_power_budget_w + 1e-2f);

  /* Switch back to RC and enable Small Gyro via wheel > threshold */
  for (int step = 0; step < 40; ++step)
  {
    HostAdvanceTick(1U);
    FeedAllMotorsNormal(0.0f, (float)M_PI / 2.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwMid, 500, 0, 0, 0, 0, 0U);
    RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
    RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
    RobotCtrlStepChassis(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  }
  assert(NearF(g_test_robot.kinetics.velocity.omega, 5.5f, 0.05f));
}

static void TestImuYawCompensationAndFallback(void)
{
  SetupRobot();

  /* Configure mock BMI088 ready on chassis */
  Bmi088Object imu = {0};
  PeripheralGuardInit(&imu.guard, "bmi088", kPeripheralTypeImu, 20U, &imu,
                      NULL);
  HostSetTick(100U);
  PeripheralGuardFeed(&imu.guard, HAL_GetTick());
  PeripheralGuardEnable(&imu.guard);
  imu.is_inited = true;
  imu.is_imu_enabled = true;
  imu.is_data_ready = true;
  imu.euler.yaw = 0.0f;

  FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlUpdateImuSnapshot(&g_test_robot, &imu);
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  assert(g_test_robot.yaw_using_imu);

  /* Chassis rotates +0.4 rad while encoder stays at 0 -> IMU world feedback = +0.4 > target(0) -> negative torque */
  HostAdvanceTick(2U);
  PeripheralGuardFeed(&imu.guard, HAL_GetTick());
  imu.euler.yaw = 0.4f;
  imu.corrected_gyro[2] = 0.5f;
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlUpdateImuSnapshot(&g_test_robot, &imu);
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  assert(g_test_robot.yaw_torque_cmd < -0.5f);

  /* IMU goes offline -> bumpless fallback to encoder-only mode (yaw_target re-anchored -> zero jump) */
  HostAdvanceTick(50U);
  PeripheralGuardUpdate(&imu.guard, HAL_GetTick());
  assert(imu.guard.state == kPeripheralStateOffline);
  RobotCtrlUpdateImuSnapshot(&g_test_robot, &imu);
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  assert(!g_test_robot.yaw_using_imu);
  assert(NearF(g_test_robot.yaw_target, g_test_robot.yaw_rel_angle, 1e-4f));
  assert(NearF(g_test_robot.yaw_torque_cmd, 0.0f, 0.01f));
}

static void TestShootFrictionHeatAndAntiJam(void)
{
  SetupRobot();

  float fric_rpm = RadSToRpm(650.0f);
  HostSetTick(100U);
  FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, fric_rpm, 0.0f, 0.0f);
  FeedDt7(0, 0, 0, 0, kRcSwMid, kRcSwMid, 0, 0, 0, 0, 0, 0U);

  RefereeGameRobotState rstate = {
      .shooter_barrel_heat_limit = 200U,
      .chassis_power_limit = 80U,
  };
  RefereePowerHeatData pheat = {
      .buffer_energy = 60U,
      .shooter_17mm_barrel_heat = 500U, // 高于限值，验证 42mm 模式忽略 17mm 热量
      .shooter_42mm_barrel_heat = 100U,
  };
  FeedRefereePacket(kRefereeCmdGameRobotState, &rstate, sizeof(rstate));
  FeedRefereePacket(kRefereeCmdPowerHeatData, &pheat, sizeof(pheat));

  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  HostAdvanceTick(1U);
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  assert(g_test_robot.friction_ready);
  assert(g_test_robot.dial_target_inited);

  /* SW1 Mid -> Up single shot advances dial target by feed_angle */
  float prev_target = g_test_robot.dial_target_angle;
  HostAdvanceTick(5U);
  FeedDt7(0, 0, 0, 0, kRcSwUp, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  assert(NearF(g_test_robot.dial_target_angle - prev_target,
               g_test_robot.shoot_cfg.feed_angle, 1e-4f));

  /* Hold SW1 Up >= burst_hold_ms -> burst shot advances when previous step settles */
  HostAdvanceTick(300U);
  FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, fric_rpm, g_test_robot.dial_target_angle,
                      0.0f);
  FeedDt7(0, 0, 0, 0, kRcSwUp, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  float before_burst = g_test_robot.dial_target_angle;
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  assert(NearF(g_test_robot.dial_target_angle - before_burst,
               g_test_robot.shoot_cfg.feed_angle, 1e-4f));

  /* Jam detection: dial stays stuck behind target for >= 150ms -> auto-reverse */
  float stuck_pos = g_test_robot.dial_target_angle - 1.0f;
  for (int i = 0; i < 20; ++i)
  {
    HostAdvanceTick(10U);
    FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, fric_rpm, stuck_pos, 0.0f);
    FeedDt7(0, 0, 0, 0, kRcSwUp, kRcSwMid, 0, 0, 0, 0, 0, 0U);
    RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
    RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
    RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
    if (g_test_robot.dial_state == kRobotDialUnjamming)
    {
      break;
    }
  }
  assert(g_test_robot.dial_state == kRobotDialUnjamming);
  assert(NearF(g_test_robot.dial_target_angle,
               g_test_robot.dial_motor.state.angle - 0.4f, 1e-4f));

  /* Unjamming completes after 200ms */
  HostAdvanceTick(210U);
  FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, fric_rpm, stuck_pos - 0.35f, 0.0f);
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  assert(g_test_robot.dial_state == kRobotDialIdle);

  /* Heat gating (42mm): heat 101 + margin 100 > limit 200 blocks firing */
  pheat.shooter_42mm_barrel_heat = 101U;
  FeedRefereePacket(kRefereeCmdPowerHeatData, &pheat, sizeof(pheat));
  HostAdvanceTick(5U);
  FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, fric_rpm, 0.0f, 0.0f);
  FeedDt7(0, 0, 0, 0, kRcSwMid, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());

  float blocked_ref = g_test_robot.dial_target_angle;
  HostAdvanceTick(5U);
  FeedDt7(0, 0, 0, 0, kRcSwUp, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  assert(NearF(g_test_robot.dial_target_angle, blocked_ref, 1e-6f));

  /* Level-1 42mm boundary: limit=100, margin=100 -> heat=0 allows firing, heat=1 blocks */
  rstate.shooter_barrel_heat_limit = 100U;
  pheat.shooter_42mm_barrel_heat = 0U;
  FeedRefereePacket(kRefereeCmdGameRobotState, &rstate, sizeof(rstate));
  FeedRefereePacket(kRefereeCmdPowerHeatData, &pheat, sizeof(pheat));
  HostAdvanceTick(5U);
  FeedDt7(0, 0, 0, 0, kRcSwMid, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  float lvl1_ref = g_test_robot.dial_target_angle;

  HostAdvanceTick(5U);
  FeedDt7(0, 0, 0, 0, kRcSwUp, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  assert(NearF(g_test_robot.dial_target_angle - lvl1_ref,
               g_test_robot.shoot_cfg.feed_angle, 1e-4f));

  pheat.shooter_42mm_barrel_heat = 1U;
  FeedRefereePacket(kRefereeCmdPowerHeatData, &pheat, sizeof(pheat));
  HostAdvanceTick(5U);
  FeedDt7(0, 0, 0, 0, kRcSwMid, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  float lvl1_blocked_ref = g_test_robot.dial_target_angle;

  HostAdvanceTick(5U);
  FeedDt7(0, 0, 0, 0, kRcSwUp, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  assert(NearF(g_test_robot.dial_target_angle, lvl1_blocked_ref, 1e-6f));

  /* Dual friction interlock: if right friction motor goes offline, both must stop */
  HostAdvanceTick(60U);
  uint8_t rx_left[8];
  BuildDjiRxFrame(0U, (int16_t)fric_rpm, 0, 30U, rx_left);
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan3, 0x201U, rx_left);
  FeedDt7(0, 0, 0, 0, kRcSwMid, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  assert(!g_test_robot.friction_ready);
  assert(!g_test_robot.friction_motors[kAppFrictionLeft].state.is_enabled);
  assert(DecodeDjiSlot(s_can_log.friction_group.data, 0U) == 0);
  assert(DecodeDjiSlot(s_can_log.friction_group.data, 1U) == 0);
}

static void TestKeyMouseInputs(void)
{
  SetupRobot();
  HostSetTick(100U);
  float fric_rpm = RadSToRpm(650.0f);
  FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, fric_rpm, 0.0f, 0.0f);

  /* Enter KeyMouse mode with F pressed (toggle friction ON) + Q pressed (spin) */
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwUp, 0, 100, 50, 0, 0,
          kKeyPressedOffsetF | kKeyPressedOffsetQ | kKeyPressedOffsetW |
              kKeyPressedOffsetShift);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  assert(g_test_robot.input.master_mode == kRobotModeKeyMouse);
  assert(g_test_robot.input.chassis_mode == kRobotChassisSpin);
  assert(g_test_robot.input.friction_enabled);
  assert(NearF(g_test_robot.input.vx_gimbal, 3.0f, 1e-4f));
  assert(g_test_robot.input.yaw_delta < 0.0f);
  assert(g_test_robot.input.pitch_delta < 0.0f);

  /* Click mouse L to fire, R key to manual unjam */
  HostAdvanceTick(5U);
  FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, fric_rpm, 0.0f, 0.0f);
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwUp, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  HostAdvanceTick(1U);
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  assert(g_test_robot.dial_target_inited);

  HostAdvanceTick(5U);
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwUp, 0, 0, 0, 1, 0, 0U);
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  assert(g_test_robot.input.fire_single_pulse);
  float before_fire = g_test_robot.dial_target_angle;
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  assert(NearF(g_test_robot.dial_target_angle - before_fire,
               g_test_robot.shoot_cfg.feed_angle, 1e-4f));

  HostAdvanceTick(5U);
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwUp, 0, 0, 0, 0, 0, kKeyPressedOffsetR);
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  assert(g_test_robot.input.manual_unjam_pulse);
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  assert(g_test_robot.dial_state == kRobotDialUnjamming);
}

static void TestCanBusIsolationAndRouting(void)
{
  SetupRobot();
  HostSetTick(50U);

  /* Same 0x201 ID on FDCAN3 must update friction_motors[0] and NOT chassis_motors[0] */
  uint8_t rx[8];
  BuildDjiRxFrame(1000U, 3000, 0, 35U, rx);
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan3, 0x201U, rx);
  assert(g_test_robot.friction_motors[kAppFrictionLeft].guard.has_rx_frame);
  assert(!g_test_robot.chassis_motors[kAppWheelLf].guard.has_rx_frame);

  /* Wrong-bus DM4310 feedback (e.g. Pitch 0x12 arriving on FDCAN2) must be ignored */
  BuildDmRxFrame(0x02U, 1U, 0.25f, 0.0f, 0.0f, rx);
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan2, 0x12U, rx);
  assert(!g_test_robot.pitch_motor.guard.has_rx_frame);

  /* Correct-bus DM4310 feedback (Pitch 0x12 on FDCAN3, Yaw 0x11 on FDCAN2, Dial 0x13 on FDCAN1) */
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan3, 0x12U, rx);
  assert(g_test_robot.pitch_motor.guard.has_rx_frame);

  BuildDmRxFrame(0x01U, 1U, 0.1f, 0.0f, 0.0f, rx);
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan2, 0x11U, rx);
  assert(g_test_robot.yaw_motor.guard.has_rx_frame);

  BuildDmRxFrame(0x03U, 1U, 0.2f, 0.0f, 0.0f, rx);
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan1, 0x13U, rx);
  assert(g_test_robot.dial_motor.guard.has_rx_frame);
}

static void TestGimbalFrameRampPhaseLeadAndStickNorm(void)
{
  SetupRobot();

  /* 1. Diagonal RC stick circular normalization: hypot(vx, vy) <= max_speed */
  HostSetTick(100U);
  FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
  FeedDt7(0, 0, -660, 660, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  float mag = hypotf(g_test_robot.input.vx_gimbal, g_test_robot.input.vy_gimbal);
  assert(NearF(mag, g_test_robot.chassis_cfg.max_speed, 1e-3f));

  /* 2. Gimbal-frame 2D ramp preserves speed vector magnitude across Small Gyro rotation */
  g_test_robot.tuning.chassis.vx_rise_rate = 100.0f;
  g_test_robot.tuning.chassis.vy_rise_rate = 100.0f;
  g_test_robot.tuning.chassis.vx_fall_rate = 100.0f;
  g_test_robot.tuning.chassis.vy_fall_rate = 100.0f;
  g_test_robot.ramp_vx_gimbal = 0.0f;
  g_test_robot.ramp_vy_gimbal = 0.0f;

  for (int step = 0; step < 60; ++step)
  {
    HostAdvanceTick(1U);
    float yaw_rel = (float)step * 0.1f;
    FeedAllMotorsNormal(0.0f, yaw_rel, 0.0f, 0.0f, 0.0f, 0.0f);
    FeedDt7(0, 0, 0, 440, kRcSwDown, kRcSwMid, 500, 0, 0, 0, 0, 0U);
    RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
    RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
    RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
    RobotCtrlStepChassis(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  }
  float target_speed = g_test_robot.input.vx_gimbal;
  float v_chassis_mag = hypotf(g_test_robot.kinetics.velocity.vx,
                               g_test_robot.kinetics.velocity.vy);
  assert(target_speed > 1.8f);
  assert(NearF(v_chassis_mag, target_speed, 0.05f));

  /* 3. Small Gyro phase lead sign: yaw_rel=0, omega=+5.5, lead=0.025s => theta_rot=-0.1375 rad */
  SetupRobot();
  Bmi088Object imu = {0};
  PeripheralGuardInit(&imu.guard, "bmi088", kPeripheralTypeImu, 20U, &imu,
                      NULL);
  HostSetTick(100U);
  PeripheralGuardFeed(&imu.guard, HAL_GetTick());
  PeripheralGuardEnable(&imu.guard);
  imu.is_inited = true;
  imu.is_imu_enabled = true;
  imu.is_data_ready = true;
  imu.euler.yaw = 0.0f;
  imu.corrected_gyro[2] = 5.5f;

  for (int step = 0; step < 30; ++step)
  {
    HostAdvanceTick(1U);
    PeripheralGuardFeed(&imu.guard, HAL_GetTick());
    FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    FeedDt7(0, 0, 0, 440, kRcSwDown, kRcSwMid, 500, 0, 0, 0, 0, 0U);
    RobotCtrlUpdateImuSnapshot(&g_test_robot, &imu);
    RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
    RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
    RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
    RobotCtrlStepChassis(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  }
  float expected_vx = g_test_robot.ramp_vx_gimbal * cosf(-5.5f * 0.025f);
  float expected_vy = g_test_robot.ramp_vx_gimbal * sinf(-5.5f * 0.025f);
  assert(NearF(g_test_robot.kinetics.velocity.vx, expected_vx, 0.02f));
  assert(NearF(g_test_robot.kinetics.velocity.vy, expected_vy, 0.02f));
  assert(g_test_robot.kinetics.velocity.vy < -0.1f);
}

static void TestWheelDecouplingClearFaultFanoutAndMouseDropGuard(void)
{
  SetupRobot();
  HostSetTick(100U);

  /* Fault both Pitch (Gimbal) and Dial (Shoot) */
  uint8_t rx_fault[8];
  BuildDmRxFrame(0x02U, 0x0AU, 0.0f, 0.0f, 0.0f, rx_fault);
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan3, 0x12U, rx_fault);
  BuildDmRxFrame(0x03U, 0x0AU, 0.0f, 0.0f, 0.0f, rx_fault);
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan1, 0x13U, rx_fault);

  /* Prime trackers so time-based 0xFB retry won't fire on next tick */
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  uint32_t pitch_tx_before = s_can_log.dm_pitch.count;
  uint32_t dial_tx_before = s_can_log.dm_dial.count;
  uint32_t seq_before = g_test_robot.clear_fault_seq;

  /* Negative wheel in SW1==Down must NOT spin and triggers one-shot clear_fault_seq */
  HostAdvanceTick(2U);
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwMid, -500, 0, 0, 0, 0, 0U);
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  assert(g_test_robot.input.chassis_mode == kRobotChassisFollow);
  assert(g_test_robot.clear_fault_seq == seq_before + 1U);

  /* Run Shoot BEFORE Gimbal: BOTH must still receive the 0xFB clear-fault pulse */
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  assert(s_can_log.dm_dial.count == dial_tx_before + 1U);
  assert(IsDmSpecialCmd(s_can_log.dm_dial.data, kDmMotorCommandClearError));
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  assert(s_can_log.dm_pitch.count == pitch_tx_before + 1U);
  assert(IsDmSpecialCmd(s_can_log.dm_pitch.data, kDmMotorCommandClearError));

  /* Holding wheel at -500 must NOT re-increment clear_fault_seq */
  HostAdvanceTick(2U);
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwMid, -500, 0, 0, 0, 0, 0U);
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  assert(g_test_robot.clear_fault_seq == seq_before + 1U);

  /* Mouse drop/repeat-frame protection: unchanged frame_count -> zero delta */
  HostAdvanceTick(2U);
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwUp, 0, 120, -60, 0, 0, 0U);
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  assert(g_test_robot.input.yaw_delta < -0.05f);
  assert(g_test_robot.input.pitch_delta > 0.02f);

  HostAdvanceTick(1U);
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  assert(NearF(g_test_robot.input.yaw_delta, 0.0f, 1e-6f));
  assert(NearF(g_test_robot.input.pitch_delta, 0.0f, 1e-6f));
}

static void TestPitchSlopeGravityProjection(void)
{
  const float slope = 20.0f * (float)M_PI / 180.0f;
  SetupRobot();

  Bmi088Object imu = {0};
  PeripheralGuardInit(&imu.guard, "bmi088", kPeripheralTypeImu, 20U, &imu,
                      NULL);
  HostSetTick(100U);
  PeripheralGuardFeed(&imu.guard, HAL_GetTick());
  PeripheralGuardEnable(&imu.guard);
  imu.is_inited = true;
  imu.is_imu_enabled = true;
  imu.is_data_ready = true;

  /* Case 1: Chassis pitched uphill (+20 deg => FLU euler.pitch = -20 deg), yaw_rel = 0 */
  imu.euler.roll = 0.0f;
  imu.euler.pitch = -slope;
  imu.euler.yaw = 0.0f;
  FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlUpdateImuSnapshot(&g_test_robot, &imu);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  /* First gimbal step transitions Probing->Disabled->Enabled via 0xFC; second step outputs torque */
  HostAdvanceTick(1U);
  PeripheralGuardFeed(&imu.guard, HAL_GetTick());
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  assert(NearF(g_test_robot.pitch_world_angle, slope, 1e-3f));
  assert(NearF(g_test_robot.pitch_torque_cmd, 0.8f * cosf(slope), 0.01f));

  /* Case 2: Chassis banked right (+20 deg roll), turret turned left (+pi/2) -> +20 deg world pitch */
  HostAdvanceTick(2U);
  PeripheralGuardFeed(&imu.guard, HAL_GetTick());
  imu.euler.roll = slope;
  imu.euler.pitch = 0.0f;
  FeedAllMotorsNormal(0.0f, (float)M_PI / 2.0f, 0.0f, 0.0f, 0.0f, 0.0f);
  RobotCtrlUpdateImuSnapshot(&g_test_robot, &imu);
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  assert(NearF(g_test_robot.pitch_world_angle, slope, 1e-3f));
  assert(NearF(g_test_robot.pitch_torque_cmd, 0.8f * cosf(slope), 0.01f));

  /* Case 3: Chassis uphill (euler.pitch = -20 deg), turret facing backward (yaw_rel = pi) -> -20 deg */
  HostAdvanceTick(2U);
  PeripheralGuardFeed(&imu.guard, HAL_GetTick());
  imu.euler.roll = 0.0f;
  imu.euler.pitch = -slope;
  FeedAllMotorsNormal(0.0f, (float)M_PI, 0.0f, 0.0f, 0.0f, 0.0f);
  RobotCtrlUpdateImuSnapshot(&g_test_robot, &imu);
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  assert(NearF(g_test_robot.pitch_world_angle, -slope, 1e-3f));
}

static void TestSingleShotWindowJamCapAndThermalDerating(void)
{
  SetupRobot();
  float fric_rpm = RadSToRpm(650.0f);
  float low_fric_rpm = RadSToRpm(200.0f);

  /* 1a. Single-shot click held in window fires when friction recovers in 50ms (< 100ms) */
  HostSetTick(100U);
  FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, low_fric_rpm, 0.0f, 0.0f);
  FeedDt7(0, 0, 0, 0, kRcSwMid, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  HostAdvanceTick(1U);
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  assert(!g_test_robot.friction_ready);
  assert(g_test_robot.dial_target_inited);

  float base_target = g_test_robot.dial_target_angle;
  HostAdvanceTick(5U);
  FeedDt7(0, 0, 0, 0, kRcSwUp, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  assert(NearF(g_test_robot.dial_target_angle, base_target, 1e-6f));
  assert(g_test_robot.single_fire_pending);

  HostAdvanceTick(50U);
  FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, fric_rpm, 0.0f, 0.0f);
  FeedDt7(0, 0, 0, 0, kRcSwMid, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  assert(NearF(g_test_robot.dial_target_angle - base_target,
               g_test_robot.shoot_cfg.feed_angle, 1e-4f));

  /* 1b. Single-shot click expires after 120ms (> 100ms) and does NOT fire */
  base_target = g_test_robot.dial_target_angle;
  HostAdvanceTick(5U);
  FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, low_fric_rpm, base_target, 0.0f);
  FeedDt7(0, 0, 0, 0, kRcSwUp, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  assert(g_test_robot.single_fire_pending);

  HostAdvanceTick(120U);
  FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, fric_rpm, base_target, 0.0f);
  FeedDt7(0, 0, 0, 0, kRcSwMid, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  assert(!g_test_robot.single_fire_pending);
  assert(NearF(g_test_robot.dial_target_angle, base_target, 1e-6f));

  /* 2. Consecutive jam retry cap: 3rd jam locks dial until manual R unjam */
  for (int retry = 1; retry <= 3; ++retry)
  {
    float stuck_pos = g_test_robot.dial_target_angle - 1.0f;
    for (int i = 0; i < 20; ++i)
    {
      HostAdvanceTick(10U);
      FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, fric_rpm, stuck_pos, 0.0f);
      FeedDt7(0, 0, 0, 0, kRcSwUp, kRcSwMid, 0, 0, 0, 0, 0, 0U);
      RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
      RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
      RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
      if (g_test_robot.dial_state == kRobotDialUnjamming ||
          g_test_robot.dial_jam_locked)
      {
        break;
      }
    }
    if (retry < 3)
    {
      assert(g_test_robot.dial_state == kRobotDialUnjamming);
      assert(!g_test_robot.dial_jam_locked);
      assert(g_test_robot.jam_retry_count == (uint8_t)retry);
      /* Complete unjam and immediately command another shot that also stalls */
      HostAdvanceTick(210U);
      FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, fric_rpm, stuck_pos - 0.35f, 0.0f);
      FeedDt7(0, 0, 0, 0, kRcSwMid, kRcSwMid, 0, 0, 0, 0, 0, 0U);
      RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
      RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
      RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
      assert(g_test_robot.dial_state == kRobotDialIdle);
      HostAdvanceTick(5U);
      FeedDt7(0, 0, 0, 0, kRcSwUp, kRcSwMid, 0, 0, 0, 0, 0, 0U);
      RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
      RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
    }
    else
    {
      assert(g_test_robot.dial_jam_locked);
      assert(g_test_robot.dial_state == kRobotDialIdle);
      assert(NearF(g_test_robot.dial_target_angle,
                   g_test_robot.dial_motor.state.angle, 1e-4f));
    }
  }

  /* Manual R in KeyMouse unlocks and enters unjamming */
  HostAdvanceTick(5U);
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwUp, 0, 0, 0, 0, 0, kKeyPressedOffsetR);
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  assert(!g_test_robot.dial_jam_locked);
  assert(g_test_robot.jam_retry_count == 0U);
  assert(g_test_robot.dial_state == kRobotDialUnjamming);

  /* 3. Linear thermal derating on DM4310 Pitch & M3508 Chassis */
  SetupRobot();
  HostSetTick(100U);
  uint8_t rx[8];
  BuildDmRxFrameWithTemp(0x02U, 1U, -0.35f, 0.0f, 0.0f, 77U, 40U, rx);
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan3, 0x12U, rx);
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());

  /* Command huge pitch error at 77 C (warn=70, max=85 -> scale = 8/15 = 0.5333 -> 3.2 Nm cap) */
  HostAdvanceTick(2U);
  FeedDt7(0, 660, 0, 0, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  g_test_robot.pitch_target = 0.50f;
  g_test_robot.pitch_td.x1 = 0.50f;
  g_test_robot.pitch_td.x2 = 0.0f;
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.4f, HAL_GetTick());
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  float expected_cap = 6.0f * ((85.0f - 77.0f) / (85.0f - 70.0f));
  assert(NearF(g_test_robot.pitch_torque_cmd, expected_cap, 0.05f));

  /* At 90 C -> zero torque */
  HostAdvanceTick(2U);
  BuildDmRxFrameWithTemp(0x02U, 1U, -0.35f, 0.0f, 0.0f, 90U, 40U, rx);
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan3, 0x12U, rx);
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  assert(NearF(g_test_robot.pitch_torque_cmd, 0.0f, 1e-6f));

  /* Chassis M3508 at 85 C -> zero current */
  BuildDjiRxFrame(0U, 0, 0, 85U, rx);
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan1, 0x201U, rx);
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan1, 0x202U, rx);
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan1, 0x203U, rx);
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan1, 0x204U, rx);
  FeedDt7(0, 0, 0, 660, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepChassis(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  for (uint8_t i = 0U; i < 4U; ++i)
  {
    assert(NearF(g_test_robot.last_allocated_currents[i], 0.0f, 1e-6f));
  }
}

static void TestRefereePowerPortGating(void)
{
  SetupRobot();
  HostSetTick(100U);
  float fric_rpm = RadSToRpm(650.0f);
  FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, fric_rpm, 0.0f, 0.0f);
  FeedDt7(0, 0, 0, 660, kRcSwMid, kRcSwMid, 0, 0, 0, 0, 0, 0U);

  /* Referee 0x0201 reports robot_id=2 with all 3 power outputs OFF */
  RefereeGameRobotState rstate = {
      .robot_id = 2U,
      .chassis_power_limit = 80U,
      .shooter_barrel_heat_limit = 100U,
      .power_management_gimbal_output = 0U,
      .power_management_chassis_output = 0U,
      .power_management_shooter_output = 0U,
  };
  FeedRefereePacket(kRefereeCmdGameRobotState, &rstate, sizeof(rstate));
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  RobotCtrlStepChassis(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());

  assert(!g_test_robot.gimbal_active);
  assert(!g_test_robot.chassis_active);
  assert(!g_test_robot.shoot_active);
  assert(!g_test_robot.gimbal_targets_inited);
  assert(IsDmSpecialCmd(s_can_log.dm_yaw.data, kDmMotorCommandDisable));
  assert(IsDmSpecialCmd(s_can_log.dm_pitch.data, kDmMotorCommandDisable));
  assert(IsDmSpecialCmd(s_can_log.dm_dial.data, kDmMotorCommandDisable));
  for (uint8_t s = 0U; s < 4U; ++s)
  {
    assert(DecodeDjiSlot(s_can_log.chassis_group.data, s) == 0);
  }
  assert(DecodeDjiSlot(s_can_log.friction_group.data, 0U) == 0);
  assert(DecodeDjiSlot(s_can_log.friction_group.data, 1U) == 0);

  /* Power ports restored with gimbal at new angle -> bumpless re-anchor */
  HostAdvanceTick(10U);
  rstate.power_management_gimbal_output = 1U;
  rstate.power_management_chassis_output = 1U;
  rstate.power_management_shooter_output = 1U;
  FeedRefereePacket(kRefereeCmdGameRobotState, &rstate, sizeof(rstate));
  FeedAllMotorsNormal(0.0f, 0.35f, 0.20f, fric_rpm, 0.50f, 0.0f);
  FeedDt7(0, 0, 0, 0, kRcSwMid, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  RobotCtrlStepChassis(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  /* First active step after power restore sends 0xFC; second step runs closed-loop re-anchor */
  HostAdvanceTick(1U);
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());

  assert(g_test_robot.gimbal_active);
  assert(g_test_robot.yaw_active);
  assert(g_test_robot.pitch_active);
  assert(g_test_robot.gimbal_targets_inited);
  assert(NearF(g_test_robot.yaw_target, 0.35f, 1e-3f));
  assert(NearF(g_test_robot.pitch_target, 0.20f, 1e-3f));
  assert(g_test_robot.chassis_active);
  assert(g_test_robot.shoot_active);
  assert(NearF(g_test_robot.dial_target_angle, 0.50f, 1e-3f));

  /* Cut chassis 24V only (gimbal=1, shooter=1): Chassis + Yaw + Dial disable; Pitch + Friction stay active */
  HostAdvanceTick(10U);
  rstate.power_management_chassis_output = 0U;
  rstate.power_management_gimbal_output = 1U;
  rstate.power_management_shooter_output = 1U;
  FeedRefereePacket(kRefereeCmdGameRobotState, &rstate, sizeof(rstate));
  FeedAllMotorsNormal(0.0f, 0.45f, 0.25f, fric_rpm, 0.50f, 0.0f);
  FeedDt7(0, 0, 0, 0, kRcSwMid, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  RobotCtrlStepChassis(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  assert(!g_test_robot.chassis_active);
  assert(!g_test_robot.yaw_active);
  assert(g_test_robot.pitch_active);
  assert(g_test_robot.friction_active);
  assert(!g_test_robot.dial_active);
  assert(g_test_robot.shoot_active);
  assert(NearF(g_test_robot.yaw_est_power_w, 0.0f, 1e-6f));
  assert(NearF(g_test_robot.dial_est_power_w, 0.0f, 1e-6f));
  assert(IsDmSpecialCmd(s_can_log.dm_yaw.data, kDmMotorCommandDisable));
  assert(IsDmSpecialCmd(s_can_log.dm_dial.data, kDmMotorCommandDisable));
  assert(!IsDmSpecialCmd(s_can_log.dm_pitch.data, kDmMotorCommandDisable));

  /* Cut gimbal & shooter 24V only (chassis=1): Pitch + Friction disable; Yaw + Dial stay active & re-anchor */
  HostAdvanceTick(10U);
  rstate.power_management_chassis_output = 1U;
  rstate.power_management_gimbal_output = 0U;
  rstate.power_management_shooter_output = 0U;
  FeedRefereePacket(kRefereeCmdGameRobotState, &rstate, sizeof(rstate));
  FeedAllMotorsNormal(0.0f, 0.60f, 0.15f, fric_rpm, 0.75f, 0.0f);
  FeedDt7(0, 0, 0, 0, kRcSwMid, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  HostAdvanceTick(1U);
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  assert(g_test_robot.yaw_active);
  assert(!g_test_robot.pitch_active);
  assert(!g_test_robot.friction_active);
  assert(g_test_robot.dial_active);
  assert(g_test_robot.yaw_target_inited);
  assert(g_test_robot.dial_target_inited);
  assert(NearF(g_test_robot.yaw_target, 0.60f, 1e-3f));
  assert(NearF(g_test_robot.dial_target_angle, 0.75f, 1e-3f));
  assert(IsDmSpecialCmd(s_can_log.dm_pitch.data, kDmMotorCommandDisable));
  assert(DecodeDjiSlot(s_can_log.friction_group.data, 0U) == 0);
  assert(DecodeDjiSlot(s_can_log.friction_group.data, 1U) == 0);
}

static void TestGimbalTdSmoothingAndSoftLimitFf(void)
{
  SetupRobot();
  HostSetTick(100U);

  /* Enable gimbal in KeyMouse mode */
  FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwUp, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  HostAdvanceTick(1U);
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());

  /* 1. 70 Hz mouse input (mouse_x=100 every 14ms with sens=0.001 => avg -7.14 rad/s) */
  float max_abs_x2 = 0.0f;
  for (int t = 0; t < 200; ++t)
  {
    HostAdvanceTick(1U);
    if ((t % 14) == 0)
    {
      FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwUp, 0, 100, 0, 0, 0, 0U);
    }
    else if ((t % 10) == 0)
    {
      /* Keep DT7 alive between 70 Hz mouse updates with zero mouse delta */
      FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwUp, 0, 0, 0, 0, 0, 0U);
    }
    FeedAllMotorsNormal(0.0f, g_test_robot.yaw_td.x1, 0.0f, 0.0f, 0.0f, 0.0f);
    RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
    RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
    RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
    if (fabsf(g_test_robot.yaw_td.x2) > max_abs_x2)
    {
      max_abs_x2 = fabsf(g_test_robot.yaw_td.x2);
    }
  }
  /* Without TD, 1-ms differentiation spikes to -100 rad/s and clips at 15 rad/s;
     with TD, yaw_td.x2 smoothly tracks ~ -7.14 rad/s without clipping spikes. */
  assert(g_test_robot.yaw_td.x2 < -4.0f && g_test_robot.yaw_td.x2 > -10.0f);
  assert(max_abs_x2 < 12.0f);

  /* 2. Pitch at upper soft limit (0.50f): keep pushing positive stick -> FF settles to 0 */
  FeedAllMotorsNormal(0.0f, g_test_robot.yaw_td.x1, 0.50f, 0.0f, 0.0f, 0.0f);
  g_test_robot.pitch_target = 0.50f;
  PidReset(&g_test_robot.pitch_pos_pid);
  PidReset(&g_test_robot.pitch_vel_pid);
  LadrcReset(&g_test_robot.pitch_vel_ladrc);
  g_test_robot.pitch_td.x1 = 0.50f;
  g_test_robot.pitch_td.x2 = 0.0f;
  GimbalFeedforwardReset(&g_test_robot.pitch_ff);
  for (int t = 0; t < 100; ++t)
  {
    HostAdvanceTick(1U);
    FeedAllMotorsNormal(0.0f, g_test_robot.yaw_td.x1, 0.50f, 0.0f, 0.0f, 0.0f);
    FeedDt7(0, 660, 0, 0, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
    RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
    RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
    RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  }
  assert(NearF(g_test_robot.pitch_target, 0.50f, 1e-6f));
  assert(NearF(g_test_robot.pitch_td.x2, 0.0f, 1e-4f));
  assert(NearF(g_test_robot.pitch_torque_cmd, 0.8f * cosf(0.50f), 0.02f));

  /* 3. Disable -> re-enable re-anchors TD states with x2=0 and zero jump */
  HostAdvanceTick(1U);
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwDown, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  assert(!g_test_robot.gimbal_active);
  assert(NearF(g_test_robot.yaw_td.x2, 0.0f, 1e-6f));
  assert(NearF(g_test_robot.pitch_td.x2, 0.0f, 1e-6f));

  HostAdvanceTick(2U);
  FeedAllMotorsNormal(0.0f, 0.40f, 0.10f, 0.0f, 0.0f, 0.0f);
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  /* Tolerance 5e-4 rad covers DM4310 16-bit position quantization (~3.8e-4 rad/LSB) */
  assert(NearF(g_test_robot.yaw_td.x1, 0.40f, 5e-4f));
  assert(NearF(g_test_robot.yaw_td.x2, 0.0f, 1e-6f));
  assert(NearF(g_test_robot.pitch_td.x1, 0.10f, 5e-4f));
  assert(NearF(g_test_robot.pitch_td.x2, 0.0f, 1e-6f));
  assert(NearF(g_test_robot.yaw_torque_cmd, 0.0f, 1e-3f));
}

static void TestChassisOfflineWheelPowerBudgetIsolation(void)
{
  /* Compare 3 online wheels + 1 offline high-speed wheel vs 3 online + 1 offline zero-speed wheel */
  float online_cur_high_offline[3] = {0};
  float online_cur_zero_offline[3] = {0};

  for (int trial = 0; trial < 2; ++trial)
  {
    SetupRobot();
    HostSetTick(100U);
    uint8_t rx[8];

    /* Bring all 4 wheels online; wheel 3 spins at 800 rad/s (~7639 rpm) in trial 0, 0 in trial 1 */
    int16_t w3_rpm = (trial == 0) ? 7639 : 0;
    BuildDjiRxFrame(0U, 0, 0, 30U, rx);
    RobotCtrlOnCanRx(&g_test_robot, &s_fdcan1, 0x201U, rx);
    RobotCtrlOnCanRx(&g_test_robot, &s_fdcan1, 0x202U, rx);
    RobotCtrlOnCanRx(&g_test_robot, &s_fdcan1, 0x203U, rx);
    BuildDjiRxFrame(0U, w3_rpm, 0, 30U, rx);
    RobotCtrlOnCanRx(&g_test_robot, &s_fdcan1, 0x204U, rx);

    /* Advance past offline timeout for wheel 3 while keeping wheels 0..2 and DT7 fresh */
    for (int step = 0; step < 12; ++step)
    {
      HostAdvanceTick(25U);
      BuildDjiRxFrame(0U, 0, 0, 30U, rx);
      RobotCtrlOnCanRx(&g_test_robot, &s_fdcan1, 0x201U, rx);
      RobotCtrlOnCanRx(&g_test_robot, &s_fdcan1, 0x202U, rx);
      RobotCtrlOnCanRx(&g_test_robot, &s_fdcan1, 0x203U, rx);
      FeedDt7(0, 0, 0, 660, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
      RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
    }
    assert(!PeripheralIsOnline(&g_test_robot.chassis_motors[3].guard));

    /* Drive hard forward under 45 W budget */
    RefereeGameRobotState rstate = {0};
    RefereePowerHeatData pheat = {0};
    rstate.robot_id = 1U;
    rstate.chassis_power_limit = 45U;
    rstate.power_management_chassis_output = 1U;
    rstate.power_management_gimbal_output = 1U;
    rstate.power_management_shooter_output = 1U;
    pheat.buffer_energy = 40U;
    FeedRefereePacket(0x0201U, &rstate, sizeof(rstate));
    FeedRefereePacket(0x0202U, &pheat, sizeof(pheat));

    for (int t = 0; t < 20; ++t)
    {
      HostAdvanceTick(1U);
      BuildDjiRxFrame(0U, 0, 0, 30U, rx);
      RobotCtrlOnCanRx(&g_test_robot, &s_fdcan1, 0x201U, rx);
      RobotCtrlOnCanRx(&g_test_robot, &s_fdcan1, 0x202U, rx);
      RobotCtrlOnCanRx(&g_test_robot, &s_fdcan1, 0x203U, rx);
      FeedDt7(0, 0, 0, 660, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
      RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
      RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
      RobotCtrlStepChassis(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
    }

    assert(NearF(g_test_robot.last_allocated_currents[3], 0.0f, 1e-6f));
    for (int i = 0; i < 3; ++i)
    {
      if (trial == 0)
      {
        online_cur_high_offline[i] = g_test_robot.last_allocated_currents[i];
      }
      else
      {
        online_cur_zero_offline[i] = g_test_robot.last_allocated_currents[i];
      }
    }
  }

  for (int i = 0; i < 3; ++i)
  {
    assert(fabsf(online_cur_high_offline[i]) > 1.0f);
    assert(NearF(online_cur_high_offline[i], online_cur_zero_offline[i], 1e-4f));
  }

  /* Verify first-tick enable does NOT misclassify a spinning wheel as offline/zero */
  SetupRobot();
  HostSetTick(100U);
  uint8_t rx[8];
  BuildDjiRxFrame(0U, 3000, 0, 30U, rx);
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan1, 0x201U, rx);
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan1, 0x202U, rx);
  BuildDjiRxFrame(0U, -3000, 0, 30U, rx);
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan1, 0x203U, rx);
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan1, 0x204U, rx);
  FeedDt7(0, 0, 0, 660, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepChassis(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  assert(g_test_robot.chassis_motors[0].guard.state == kPeripheralStateEnabled);
  assert(fabsf(g_test_robot.last_allocated_currents[0]) > 0.1f);
}

static void TestFrictionLadrcAccelFeedforward(void)
{
  SetupRobot();
  g_test_robot.tuning.shoot.friction_ramp_rise_rate = 600.0f;
  g_test_robot.tuning.shoot.friction_ramp_fall_rate = 800.0f;
  HostSetTick(100U);

  /* Turn friction wheels on */
  FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
  FeedDt7(0, 0, 0, 0, kRcSwMid, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());

  /* During ramp-up, ff_accel should match +600 rad/s^2 (with reduction ratio) */
  float red_l = g_test_robot.motor_map.shoot_friction[kAppFrictionLeft].reduction_ratio;
  float red_r = g_test_robot.motor_map.shoot_friction[kAppFrictionRight].reduction_ratio;
  assert(NearF(g_test_robot.friction_motors[kAppFrictionLeft].state.ff_accel,
               600.0f * red_l, 1.0f));
  assert(NearF(g_test_robot.friction_motors[kAppFrictionRight].state.ff_accel,
               600.0f * red_r, 1.0f));
  /* With b0=150, 600/150 = 4.0 A feedforward contribution on top of speed error */
  assert(g_test_robot.friction_motors[kAppFrictionLeft].state.given_current > 3.5f);

  /* Ramp all the way to steady state (650 / 600 = 1.084 s -> 1200 ticks) */
  float fric_rpm = RadSToRpm(g_test_robot.shoot_cfg.friction_omega);
  for (int t = 0; t < 1200; ++t)
  {
    HostAdvanceTick(1U);
    FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, fric_rpm, 0.0f, 0.0f);
    FeedDt7(0, 0, 0, 0, kRcSwMid, kRcSwMid, 0, 0, 0, 0, 0, 0U);
    RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
    RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
    RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  }
  assert(NearF(g_test_robot.friction_motors[kAppFrictionLeft].state.ff_accel,
               0.0f, 1e-4f));
  assert(NearF(g_test_robot.friction_motors[kAppFrictionRight].state.ff_accel,
               0.0f, 1e-4f));

  /* Disable friction wheels -> ff_accel explicitly cleared to 0 */
  HostAdvanceTick(1U);
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwDown, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  assert(NearF(g_test_robot.friction_motors[kAppFrictionLeft].state.ff_accel,
               0.0f, 1e-6f));
  assert(NearF(g_test_robot.friction_motors[kAppFrictionRight].state.ff_accel,
               0.0f, 1e-6f));
}

static void TestPitch3DSideSlopeGravityProjection(void)
{
  const float slope = 20.0f * (float)M_PI / 180.0f;
  SetupRobot();

  Bmi088Object imu = {0};
  PeripheralGuardInit(&imu.guard, "bmi088", kPeripheralTypeImu, 20U, &imu,
                      NULL);
  HostSetTick(100U);
  PeripheralGuardFeed(&imu.guard, HAL_GetTick());
  PeripheralGuardEnable(&imu.guard);
  imu.is_inited = true;
  imu.is_imu_enabled = true;
  imu.is_data_ready = true;

  /* 1. Side-slope roll=+20 deg, yaw_rel=0, pitch_rel=0 -> 0.8 * cos(20 deg) (not 0.8!) */
  imu.euler.roll = slope;
  imu.euler.pitch = 0.0f;
  imu.euler.yaw = 0.0f;
  FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlUpdateImuSnapshot(&g_test_robot, &imu);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  HostAdvanceTick(1U);
  PeripheralGuardFeed(&imu.guard, HAL_GetTick());
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  assert(NearF(g_test_robot.pitch_torque_cmd, 0.8f * cosf(slope), 0.01f));

  /* 2. Extreme 90 deg side-slope roll, yaw_rel=0, pitch_rel=0 -> gravity lies along pitch axis => 0 Nm */
  HostAdvanceTick(2U);
  PeripheralGuardFeed(&imu.guard, HAL_GetTick());
  imu.euler.roll = (float)M_PI / 2.0f;
  RobotCtrlUpdateImuSnapshot(&g_test_robot, &imu);
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  assert(NearF(g_test_robot.pitch_torque_cmd, 0.0f, 0.01f));
}

static void TestGimbalLadrcVelocityLoopAndAccelFf(void)
{
  SetupRobot();
  HostSetTick(100U);

  /* Disable gravity FF on Pitch so torque reflects pure LADRC + accel FF */
  g_test_robot.tuning.gimbal.pitch_ff.enable_gravity_ff = false;
  g_test_robot.pitch_ff.config.enable_gravity_ff = false;
  g_test_robot.tuning.gimbal.use_ladrc_vel_loop = true;

  FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwUp, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  HostAdvanceTick(1U);
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());

  /* Feed right-click vision command with pure yaw_acceleration = 25 rad/s^2 (b0=25 -> +1.0 Nm FF) */
  RobotVisionCommand vcmd = {
      .valid = true,
      .mode = 1U,
      .yaw = 0.0f,
      .yaw_velocity = 0.0f,
      .yaw_acceleration = 25.0f,
      .pitch = 0.0f,
      .pitch_velocity = 0.0f,
      .pitch_acceleration = 0.0f,
  };
  HostAdvanceTick(1U);
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwUp, 0, 0, 0, 0, 1, 0U);
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlUpdateVisionCommand(&g_test_robot, &vcmd);
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  assert(NearF(g_test_robot.yaw_torque_cmd, 1.0f, 0.02f));

  /* Verify LESO rejects constant disturbance when motor stalls at 0 despite +0.5 rad error */
  vcmd.yaw = 0.5f;
  vcmd.yaw_acceleration = 0.0f;
  RobotCtrlUpdateVisionCommand(&g_test_robot, &vcmd);
  float first_torque = 0.0f;
  for (int t = 0; t < 40; ++t)
  {
    HostAdvanceTick(1U);
    FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwUp, 0, 0, 0, 0, 1, 0U);
    RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
    RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
    RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
    if (t == 0)
    {
      first_torque = g_test_robot.yaw_torque_cmd;
    }
  }
  assert(g_test_robot.yaw_torque_cmd > first_torque + 0.5f);
  assert(fabsf(g_test_robot.yaw_vel_ladrc.z2) > 1.0f);
}

static void TestVisionAutoAimArbitrationAndFireControl(void)
{
  SetupRobot();
  HostSetTick(100U);

  Bmi088Object imu = {0};
  PeripheralGuardInit(&imu.guard, "bmi088", kPeripheralTypeImu, 20U, &imu,
                      NULL);
  PeripheralGuardFeed(&imu.guard, HAL_GetTick());
  PeripheralGuardEnable(&imu.guard);
  imu.is_inited = true;
  imu.is_imu_enabled = true;
  imu.is_data_ready = true;
  imu.euler.roll = 0.0f;
  imu.euler.pitch = -0.10f; /* Chassis uphill +0.10 rad */
  imu.euler.yaw = 0.0f;

  float fric_rpm = RadSToRpm(650.0f);
  FeedAllMotorsNormal(0.0f, 3.0f, 0.0f, fric_rpm, 0.0f, 0.0f);
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwUp, 0, 0, 0, 0, 0, kKeyPressedOffsetF);
  RobotCtrlUpdateImuSnapshot(&g_test_robot, &imu);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());

  /* Enable step complete; check uplink uses default 15.5 m/s 42mm speed and q_wg */
  HostAdvanceTick(1U);
  PeripheralGuardFeed(&imu.guard, HAL_GetTick());
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());

  const float expected_pitch_offset = asinf(sinf(0.10f) * cosf(3.0f));
  RobotVisionUplinkState up = {0};
  assert(RobotCtrlBuildVisionState(&g_test_robot, &g_referee, &up));
  assert(NearF(up.bullet_speed, 15.5f, 1e-4f));
  assert(NearF(up.pitch, expected_pitch_offset, 2e-3f));
  float qnorm = sqrtf(up.q[0] * up.q[0] + up.q[1] * up.q[1] +
                      up.q[2] * up.q[2] + up.q[3] * up.q[3]);
  assert(NearF(qnorm, 1.0f, 1e-4f));

  /* Feed referee 0x0207 42mm shoot speed -> uplink updates */
  RefereeShootData sdata = {
      .bullet_type = 2U,
      .shooter_number = 1U,
      .launching_frequency = 4U,
      .initial_speed = 15.8f,
  };
  FeedRefereePacket(0x0207U, &sdata, sizeof(sdata));
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  assert(RobotCtrlBuildVisionState(&g_test_robot, &g_referee, &up));
  assert(NearF(up.bullet_speed, 15.8f, 1e-3f));

  /* Right-click + mode=2 command crossing +pi -> shortest-path yaw target > pi */
  RobotVisionCommand vcmd = {
      .valid = true,
      .mode = 2U,
      .yaw = -3.0f, /* Across +pi from +3.0 rad => err = +0.2832 rad */
      .yaw_velocity = 1.0f,
      .yaw_acceleration = 5.0f,
      .pitch = 0.25f, /* World pitch +0.25 - offset(+0.10) => rel +0.15 */
      .pitch_velocity = 0.2f,
      .pitch_acceleration = 2.0f,
      .fire_rate_hz = 5U,
  };
  HostAdvanceTick(2U);
  PeripheralGuardFeed(&imu.guard, HAL_GetTick());
  FeedAllMotorsNormal(0.0f, 3.0f, 0.0f, fric_rpm, 0.0f, 0.0f);
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwUp, 0, 0, 0, 0, 1, 0U);
  RobotCtrlUpdateImuSnapshot(&g_test_robot, &imu);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlUpdateVisionCommand(&g_test_robot, &vcmd);
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  assert(g_test_robot.vision_controlling);
  assert(g_test_robot.yaw_target > 3.2f);
  assert(NearF(g_test_robot.pitch_target, 0.25f - expected_pitch_offset, 1e-2f));
  assert(NearF(g_test_robot.vision_fire_freq_hz, 5.0f, 1e-4f));

  /* Advance 210 ms (> 200 ms period for 5 Hz) keeping DT7 fresh -> dial triggers 1 shot & increments count */
  for (int k = 0; k < 5; ++k)
  {
    HostAdvanceTick(42U);
    FeedAllMotorsNormal(0.0f, 3.0f, 0.0f, fric_rpm, 0.0f, 0.0f);
    FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwUp, 0, 0, 0, 0, 1, 0U);
    RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
    RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  }
  assert(g_test_robot.shot_bullet_count == 1U);
  assert(NearF(g_test_robot.dial_target_angle,
               g_test_robot.shoot_cfg.feed_angle, 5e-4f));

  /* Release right-click -> bumpless exit from vision control */
  HostAdvanceTick(2U);
  PeripheralGuardFeed(&imu.guard, HAL_GetTick());
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwUp, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  assert(!g_test_robot.vision_controlling);
  assert(NearF(g_test_robot.vision_fire_freq_hz, 0.0f, 1e-6f));
  assert(NearF(g_test_robot.yaw_target, 3.0f, 1e-3f));
}

static void TestDialQuinticTrajectory(void)
{
  SetupRobot();
  g_test_robot.tuning.shoot.dial_shot_duration_s = 0.05f;
  HostSetTick(100U);
  float fric_rpm = RadSToRpm(650.0f);

  FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, fric_rpm, 0.0f, 0.0f);
  FeedDt7(0, 0, 0, 0, kRcSwMid, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  HostAdvanceTick(1U);
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  assert(g_test_robot.friction_ready);

  /* Trigger single shot at 1 kHz */
  HostAdvanceTick(1U);
  FeedDt7(0, 0, 0, 0, kRcSwUp, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  float target = g_test_robot.shoot_cfg.feed_angle;
  assert(NearF(g_test_robot.dial_target_angle, target, 5e-4f));
  /* At t=1ms of 50ms quintic profile, position should barely have moved (smooth S-curve) */
  assert(g_test_robot.dial_traj.position < 0.05f * target);

  float peak_vel = 0.0f;
  for (int t = 1; t < 50; ++t)
  {
    HostAdvanceTick(1U);
    FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, fric_rpm, g_test_robot.dial_traj.position,
                        g_test_robot.dial_traj.velocity);
    FeedDt7(0, 0, 0, 0, kRcSwMid, kRcSwMid, 0, 0, 0, 0, 0, 0U);
    RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
    RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
    RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
    if (g_test_robot.dial_traj.velocity > peak_vel)
    {
      peak_vel = g_test_robot.dial_traj.velocity;
    }
  }
  assert(peak_vel > 10.0f);
  assert(NearF(g_test_robot.dial_traj.position, target, 5e-4f));
  assert(NearF(g_test_robot.dial_traj.velocity, 0.0f, 1e-4f));
}

static void TestChassisYawJointPowerBudget(void)
{
  /* 1. Normal joint budgeting: Yaw draws significant power, wheels receive remaining budget */
  SetupRobot();
  HostSetTick(100U);
  FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RefereeGameRobotState rstate = {
      .robot_id = 1U,
      .chassis_power_limit = 50U,
      .power_management_chassis_output = 1U,
      .power_management_gimbal_output = 1U,
      .power_management_shooter_output = 1U,
  };
  RefereePowerHeatData pheat = {.buffer_energy = 40U};
  FeedRefereePacket(kRefereeCmdGameRobotState, &rstate, sizeof(rstate));
  FeedRefereePacket(kRefereeCmdPowerHeatData, &pheat, sizeof(pheat));

  /* Enable motors cleanly */
  for (int i = 0; i < 3; ++i)
  {
    HostAdvanceTick(1U);
    FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
    RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
    RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
    RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
    RobotCtrlStepChassis(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  }

  /* Command fast yaw step + forward chassis drive while yaw spins at 4.0 rad/s */
  for (int step = 0; step < 15; ++step)
  {
    HostAdvanceTick(1U);
    FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    uint8_t rx_yaw[8];
    BuildDmRxFrame(0x11U, 1U, 0.0f, 4.0f, 0.0f, rx_yaw);
    RobotCtrlOnCanRx(&g_test_robot, &s_fdcan2, 0x11U, rx_yaw);
    FeedDt7(660, 0, 0, 660, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
    RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
    RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
    RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
    RobotCtrlStepChassis(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  }
  assert(g_test_robot.yaw_est_power_w > 5.0f);
  assert(NearF(g_test_robot.last_power_budget_w, 50.0f, 1e-3f));
  assert(NearF(g_test_robot.last_wheels_power_budget_w,
               g_test_robot.last_power_budget_w - g_test_robot.yaw_est_power_w,
               1e-3f));
  assert(g_test_robot.last_chassis_est_power_w <=
         g_test_robot.last_power_budget_w + 1e-2f);
  assert(fabsf(g_test_robot.last_allocated_currents[0] -
               g_test_robot.last_allocated_currents[1]) < 1e-3f);

  /* 2. Extreme low rail budget + yaw stall: Yaw torque is clamped by single-axis PowerAllocate */
  SetupRobot();
  HostSetTick(100U);
  rstate.chassis_power_limit = 20U;
  pheat.buffer_energy = 40U;
  FeedRefereePacket(kRefereeCmdGameRobotState, &rstate, sizeof(rstate));
  FeedRefereePacket(kRefereeCmdPowerHeatData, &pheat, sizeof(pheat));
  for (int i = 0; i < 3; ++i)
  {
    HostAdvanceTick(1U);
    FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
    RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
    RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
    RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
    RobotCtrlStepChassis(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  }
  for (int step = 0; step < 30; ++step)
  {
    HostAdvanceTick(1U);
    FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    FeedDt7(660, 0, 0, 0, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
    RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
    RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
    RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
    RobotCtrlStepChassis(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  }
  /* At stall with 20 W budget: 1.15 * tau^2 + 1.5 <= 20 => |tau| <= sqrt(18.5/1.15) ~= 4.01 Nm < 6.0 Nm */
  assert(isfinite(g_test_robot.yaw_torque_cmd));
  assert(fabsf(g_test_robot.yaw_torque_cmd) <= 4.05f);
  assert(g_test_robot.yaw_est_power_w <= 20.0f + 1e-2f);
  assert(isfinite(g_test_robot.yaw_vel_ladrc.z2));

  /* 3. Three-way joint budgeting (Yaw + Dial + 4x M3508) under 50 W budget */
  SetupRobot();
  HostSetTick(100U);
  float fric_rpm = RadSToRpm(650.0f);
  rstate.chassis_power_limit = 50U;
  rstate.shooter_barrel_heat_limit = 200U;
  pheat.buffer_energy = 40U;
  pheat.shooter_42mm_barrel_heat = 0U;
  FeedRefereePacket(kRefereeCmdGameRobotState, &rstate, sizeof(rstate));
  FeedRefereePacket(kRefereeCmdPowerHeatData, &pheat, sizeof(pheat));

  for (int i = 0; i < 4; ++i)
  {
    HostAdvanceTick(1U);
    FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, fric_rpm, 0.0f, 0.0f);
    FeedDt7(0, 0, 0, 0, kRcSwMid, kRcSwMid, 0, 0, 0, 0, 0, 0U);
    RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
    RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
    RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
    RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
    RobotCtrlStepChassis(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  }

  /* Trigger a single shot and hold dial behind target while Yaw spins & chassis drives */
  for (int step = 0; step < 15; ++step)
  {
    HostAdvanceTick(1U);
    FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, fric_rpm, 0.0f, 0.0f);
    uint8_t rx_yaw[8];
    uint8_t rx_dial[8];
    BuildDmRxFrame(0x11U, 1U, 0.0f, 4.0f, 0.0f, rx_yaw);
    BuildDmRxFrame(0x13U, 1U, 0.0f, 0.0f, 0.0f, rx_dial);
    RobotCtrlOnCanRx(&g_test_robot, &s_fdcan2, 0x11U, rx_yaw);
    RobotCtrlOnCanRx(&g_test_robot, &s_fdcan1, 0x13U, rx_dial);
    FeedDt7(660, 0, 0, 660, kRcSwUp, kRcSwMid, 0, 0, 0, 0, 0, 0U);
    RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
    RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
    RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
    RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
    RobotCtrlStepChassis(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  }
  assert(g_test_robot.yaw_est_power_w > 5.0f);
  assert(g_test_robot.dial_est_power_w > 3.0f);
  assert(NearF(g_test_robot.last_power_budget_w, 50.0f, 1e-3f));
  assert(NearF(g_test_robot.last_wheels_power_budget_w,
               fmaxf(0.0f, g_test_robot.last_power_budget_w -
                               g_test_robot.yaw_est_power_w -
                               g_test_robot.dial_est_power_w),
               1e-3f));
  assert(g_test_robot.last_chassis_est_power_w <=
         g_test_robot.last_power_budget_w + 1e-2f);

  /* 4. Extreme low rail budget (20 W) with Yaw + Dial both stalled: Yaw > Dial priority */
  SetupRobot();
  HostSetTick(100U);
  rstate.chassis_power_limit = 20U;
  rstate.shooter_barrel_heat_limit = 200U;
  pheat.buffer_energy = 40U;
  FeedRefereePacket(kRefereeCmdGameRobotState, &rstate, sizeof(rstate));
  FeedRefereePacket(kRefereeCmdPowerHeatData, &pheat, sizeof(pheat));
  for (int i = 0; i < 4; ++i)
  {
    HostAdvanceTick(1U);
    FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, fric_rpm, 0.0f, 0.0f);
    FeedDt7(0, 0, 0, 0, kRcSwMid, kRcSwMid, 0, 0, 0, 0, 0, 0U);
    RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
    RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
    RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
    RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
    RobotCtrlStepChassis(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  }
  for (int step = 0; step < 30; ++step)
  {
    HostAdvanceTick(1U);
    FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, fric_rpm, 0.0f, 0.0f);
    FeedDt7(660, 0, 0, 0, kRcSwUp, kRcSwMid, 0, 0, 0, 0, 0, 0U);
    RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
    RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
    RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
    RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
    RobotCtrlStepChassis(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  }
  assert(g_test_robot.yaw_est_power_w + g_test_robot.dial_est_power_w <=
         20.0f + 1e-2f);
  assert(NearF(g_test_robot.last_wheels_power_budget_w,
               fmaxf(0.0f, 20.0f - g_test_robot.yaw_est_power_w -
                               g_test_robot.dial_est_power_w),
               1e-3f));
  assert(isfinite(g_test_robot.dial_torque_cmd));
  assert(isfinite(g_test_robot.dial_vel_pid.error_sum));
}

static void TestPitchGravityLinkageAndTdAccelFf(void)
{
  const float deg2rad = (float)M_PI / 180.0f;
  const GravityCompConfig pitch_gcomp = {
      .enable_gravity = true,
      .kg_gravity = 2.9588f,
      .com_phase_rad = 0.11868f,
      .spring_mode = kSpringCompLinkage,
      .linkage_r1 = 0.058630f,
      .linkage_r2 = 0.023171f,
      .linkage_angle_offset = -1.243871f,
      .linkage_rest_length = 0.0300f,
      .linkage_stiffness = 1960.0f,
      .linkage_preload = 0.0f,
      .linkage_torque_sign = 1.0f,
      .linkage_tension_only = true,
      .output_limit = 4.0f,
  };

  /* 1. Flat gravity + TF10 spring linkage (no double-counting even if pitch_ff.enable_gravity_ff=true) */
  for (int dup_flag = 0; dup_flag < 2; ++dup_flag)
  {
    SetupRobot();
    g_test_robot.tuning.gimbal.pitch_gravity_comp = pitch_gcomp;
    g_test_robot.tuning.gimbal.pitch_ff.enable_gravity_ff = (dup_flag == 1);
    g_test_robot.pitch_ff.config.enable_gravity_ff = (dup_flag == 1);
    g_test_robot.tuning.gimbal.pitch_ff.kg_gravity = pitch_gcomp.kg_gravity;
    g_test_robot.pitch_ff.config.kg_gravity = pitch_gcomp.kg_gravity;
    g_test_robot.tuning.gimbal.pitch_ff.gravity_zero_angle =
        pitch_gcomp.com_phase_rad;
    g_test_robot.pitch_ff.config.gravity_zero_angle =
        pitch_gcomp.com_phase_rad;

    HostSetTick(100U);
    FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
    RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
    RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
    RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
    HostAdvanceTick(1U);
    RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
    assert(NearF(g_test_robot.pitch_torque_cmd, 1.77463f, 0.02f));
  }

  /* 2. 3D roll=20 deg side slope scales only gravity while keeping spring torque invariant */
  {
    SetupRobot();
    g_test_robot.tuning.gimbal.pitch_gravity_comp = pitch_gcomp;
    g_test_robot.tuning.gimbal.pitch_ff.enable_gravity_ff = false;
    g_test_robot.pitch_ff.config.enable_gravity_ff = false;

    Bmi088Object imu = {0};
    PeripheralGuardInit(&imu.guard, "bmi088", kPeripheralTypeImu, 20U, &imu,
                        NULL);
    HostSetTick(100U);
    PeripheralGuardFeed(&imu.guard, HAL_GetTick());
    PeripheralGuardEnable(&imu.guard);
    imu.is_inited = true;
    imu.is_imu_enabled = true;
    imu.is_data_ready = true;
    imu.euler.roll = 20.0f * deg2rad;
    imu.euler.pitch = 0.0f;
    imu.euler.yaw = 0.0f;

    FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
    RobotCtrlUpdateImuSnapshot(&g_test_robot, &imu);
    RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
    RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
    RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
    HostAdvanceTick(1U);
    PeripheralGuardFeed(&imu.guard, HAL_GetTick());
    RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
    float expected_3d = 2.93799f * cosf(20.0f * deg2rad) - 1.16335f;
    assert(NearF(g_test_robot.pitch_torque_cmd, expected_3d, 0.02f));
  }

  /* 3. TD inertial acceleration FF in both LADRC and PID modes */
  for (int use_ladrc = 1; use_ladrc >= 0; --use_ladrc)
  {
    float torque_no_dyn = 0.0f;
    float torque_with_dyn = 0.0f;
    float accel_ff_seen = 0.0f;
    float accel_filt_seen = 0.0f;
    float fh_seen = 0.0f;

    for (int dyn_on = 0; dyn_on < 2; ++dyn_on)
    {
      SetupRobot();
      g_test_robot.tuning.gimbal.use_ladrc_vel_loop = (use_ladrc == 1);
      g_test_robot.tuning.gimbal.pitch_ff.enable_gravity_ff = false;
      g_test_robot.pitch_ff.config.enable_gravity_ff = false;
      g_test_robot.tuning.gimbal.pitch_ff.enable_dynamic_ff = (dyn_on == 1);
      g_test_robot.pitch_ff.config.enable_dynamic_ff = (dyn_on == 1);
      g_test_robot.tuning.gimbal.pitch_ff.ka_acc = 0.035f;
      g_test_robot.pitch_ff.config.ka_acc = 0.035f;
      g_test_robot.tuning.gimbal.pitch_ff.acc_ff_limit = 40.0f;
      g_test_robot.pitch_ff.config.acc_ff_limit = 40.0f;
      g_test_robot.tuning.gimbal.pitch_ff.lpf_cutoff_hz = 30.0f;
      g_test_robot.pitch_ff.config.lpf_cutoff_hz = 30.0f;

      HostSetTick(100U);
      FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
      FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
      RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
      RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
      RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
      HostAdvanceTick(1U);
      RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());

      g_test_robot.pitch_target = 0.30f;
      for (int t = 0; t < 15; ++t)
      {
        HostAdvanceTick(1U);
        FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
        RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
        RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
        RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
      }
      if (dyn_on == 0)
      {
        torque_no_dyn = g_test_robot.pitch_torque_cmd;
      }
      else
      {
        torque_with_dyn = g_test_robot.pitch_torque_cmd;
        fh_seen = g_test_robot.pitch_td.fh;
        accel_filt_seen = g_test_robot.pitch_ff.accel_filtered;
        accel_ff_seen = g_test_robot.pitch_ff.last_output.accel_ff;
      }
    }
    assert(fh_seen > 1.0f);
    assert(accel_filt_seen > 0.0f && accel_filt_seen <= 40.0f + 1e-4f);
    assert(torque_with_dyn > torque_no_dyn + 0.1f);
    if (use_ladrc == 0)
    {
      assert(NearF(accel_ff_seen, 0.035f * accel_filt_seen, 1e-4f));
      assert(accel_ff_seen <= 1.40f + 1e-4f);
    }
  }

  /* 4. Soft-limit clamping on pitch_pos_ref zeroes pitch_ref_accel */
  {
    SetupRobot();
    g_test_robot.tuning.gimbal.pitch_ff.enable_gravity_ff = false;
    g_test_robot.pitch_ff.config.enable_gravity_ff = false;
    g_test_robot.tuning.gimbal.pitch_ff.enable_dynamic_ff = true;
    g_test_robot.pitch_ff.config.enable_dynamic_ff = true;
    g_test_robot.tuning.gimbal.pitch_ff.acc_ff_limit = 40.0f;
    g_test_robot.pitch_ff.config.acc_ff_limit = 40.0f;
    g_test_robot.tuning.gimbal.pitch_ff.lpf_cutoff_hz = 0.0f;
    g_test_robot.pitch_ff.config.lpf_cutoff_hz = 0.0f;

    HostSetTick(100U);
    FeedAllMotorsNormal(0.0f, 0.0f, 0.48f, 0.0f, 0.0f, 0.0f);
    FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
    RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
    RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
    RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
    HostAdvanceTick(1U);
    RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());

    g_test_robot.pitch_target = g_test_robot.gimbal_cfg.pitch_max;
    g_test_robot.pitch_td.x1 = g_test_robot.gimbal_cfg.pitch_max + 0.05f;
    g_test_robot.pitch_td.x2 = 0.5f;
    g_test_robot.pitch_td.fh = 50.0f;
    HostAdvanceTick(1U);
    RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
    assert(NearF(g_test_robot.pitch_ff.accel_filtered, 0.0f, 1e-6f));
  }
}

static void TestYawSoftLimitBlocksSpinAndClampsBothModes(void)
{
  const float kLimit = (float)M_PI / 2.0f;

  /* 1. yaw_max > yaw_min blocks spin in DT7, KeyMouse Q, and StepChassis */
  SetupRobot();
  g_test_robot.gimbal_cfg.yaw_min = -kLimit;
  g_test_robot.gimbal_cfg.yaw_max = kLimit;
  g_test_robot.tuning.input.enable_spin = true;
  g_test_robot.tuning.gimbal.use_imu_yaw_comp = false;
  HostSetTick(100U);
  FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwMid, 500, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  assert(g_test_robot.input.chassis_mode == kRobotChassisFollow);

  HostAdvanceTick(2U);
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwUp, 0, 0, 0, 0, 0, kKeyPressedOffsetQ);
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  assert(g_test_robot.input.master_mode == kRobotModeKeyMouse);
  assert(g_test_robot.input.chassis_mode == kRobotChassisFollow);

  /* Direct kRobotChassisSpin injection is still downgraded inside StepChassis */
  g_test_robot.input.chassis_mode = kRobotChassisSpin;
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  RobotCtrlStepChassis(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  assert(NearF(g_test_robot.last_chassis_omega_cmd, 0.0f, 0.1f));

  /* 2. Clamp yaw_target and TD ref to [-pi/2, +pi/2] under !use_imu */
  HostAdvanceTick(2U);
  FeedAllMotorsNormal(0.0f, 1.5f, 0.0f, 0.0f, 0.0f, 0.0f);
  FeedDt7(-660, 0, 0, 0, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  for (int i = 0; i < 400; ++i)
  {
    HostAdvanceTick(1U);
    FeedAllMotorsNormal(0.0f, 1.5f, 0.0f, 0.0f, 0.0f, 0.0f);
    FeedDt7(-660, 0, 0, 0, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
    RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
    RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  }
  assert(g_test_robot.yaw_target <= kLimit + 1e-5f);
  assert(g_test_robot.yaw_target >= -kLimit - 1e-5f);

  g_test_robot.yaw_td.x1 = kLimit + 0.3f;
  g_test_robot.yaw_td.x2 = 2.0f;
  HostAdvanceTick(1U);
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  assert(g_test_robot.yaw_target <= kLimit + 1e-5f);

  /* 3. Clamp yaw_target to [chassis_yaw - pi/2, chassis_yaw + pi/2] under use_imu */
  SetupRobot();
  g_test_robot.gimbal_cfg.yaw_min = -kLimit;
  g_test_robot.gimbal_cfg.yaw_max = kLimit;
  g_test_robot.tuning.gimbal.use_imu_yaw_comp = true;

  Bmi088Object imu = {0};
  imu.is_inited = true;
  imu.is_imu_enabled = true;
  imu.is_data_ready = true;
  imu.euler.yaw = 1.0f;
  imu.corrected_gyro[2] = 0.0f;
  imu.gyro_bias[2] = 0.0f;
  PeripheralGuardInit(&imu.guard, "bmi088", kPeripheralTypeImu, 30U, &imu,
                      NULL);
  HostSetTick(100U);
  PeripheralGuardFeed(&imu.guard, HAL_GetTick());
  PeripheralGuardEnable(&imu.guard);
  assert(PeripheralManagerRegister(&imu.guard, false));

  FeedAllMotorsNormal(0.0f, 1.4f, 0.0f, 0.0f, 0.0f, 0.0f);
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlUpdateImuSnapshot(&g_test_robot, &imu);
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  HostAdvanceTick(1U);
  PeripheralGuardFeed(&imu.guard, HAL_GetTick());
  RobotCtrlUpdateImuSnapshot(&g_test_robot, &imu);
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  assert(g_test_robot.yaw_using_imu);

  for (int i = 0; i < 400; ++i)
  {
    HostAdvanceTick(1U);
    PeripheralGuardFeed(&imu.guard, HAL_GetTick());
    FeedAllMotorsNormal(0.0f, 1.5f, 0.0f, 0.0f, 0.0f, 0.0f);
    FeedDt7(-660, 0, 0, 0, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
    RobotCtrlUpdateImuSnapshot(&g_test_robot, &imu);
    RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
    RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  }
  assert(g_test_robot.yaw_target <= 1.0f + kLimit + 1e-4f);
  assert(g_test_robot.yaw_target >= 1.0f - kLimit - 1e-4f);
}

static void TestEncoderOnlyFollowDecouplingNoRunaway(void)
{
  const float kLimit = (float)M_PI / 2.0f;
  SetupRobot();
  g_test_robot.gimbal_cfg.yaw_min = -kLimit;
  g_test_robot.gimbal_cfg.yaw_max = kLimit;
  g_test_robot.tuning.gimbal.use_imu_yaw_comp = false;
  g_test_robot.tuning.input.enable_spin = false;
  g_test_robot.tuning.input.enable_keymouse = false;

  float sim_yaw_rel = 0.0f;
  HostSetTick(100U);
  FeedAllMotorsNormal(0.0f, sim_yaw_rel, 0.0f, 0.0f, 0.0f, 0.0f);
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  RobotCtrlStepChassis(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());

  /* Hold right stick left (ch0=-660 -> +yaw_delta) for 1500 ms */
  for (int i = 0; i < 1500; ++i)
  {
    HostAdvanceTick(1U);
    sim_yaw_rel += (g_test_robot.yaw_target - sim_yaw_rel) * 0.1f;
    FeedAllMotorsNormal(0.0f, sim_yaw_rel, 0.0f, 0.0f, 0.0f, 0.0f);
    FeedDt7(-660, 0, 0, 0, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
    RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
    RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
    RobotCtrlStepChassis(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  }
  assert(g_test_robot.yaw_target > 0.2f);
  assert(g_test_robot.yaw_target <= kLimit + 1e-4f);
  assert(g_test_robot.last_chassis_omega_cmd > 1.0f);

  /* Release stick -> virtual heading decoupling must converge yaw_target/yaw_rel/omega to ~0 */
  for (int i = 0; i < 1500; ++i)
  {
    HostAdvanceTick(1U);
    sim_yaw_rel += (g_test_robot.yaw_target - sim_yaw_rel) * 0.1f;
    FeedAllMotorsNormal(0.0f, sim_yaw_rel, 0.0f, 0.0f, 0.0f, 0.0f);
    FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
    RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
    RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
    RobotCtrlStepChassis(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  }
  assert(fabsf(g_test_robot.yaw_target) < 0.05f);
  assert(fabsf(sim_yaw_rel) < 0.05f);
  assert(fabsf(g_test_robot.last_chassis_omega_cmd) < 0.1f);
}

static void TestDt7OnlyNoKeyMouseMode(void)
{
  SetupRobot();
  g_test_robot.tuning.input.enable_keymouse = false;
  g_test_robot.tuning.input.enable_spin = false;
  g_test_robot.tuning.vision.enabled = false;
  HostSetTick(100U);
  FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);

  /* SW2 Up acts as DT7 Separate mode with full stick control and no vision takeover */
  FeedDt7(-330, 0, 0, 660, kRcSwMid, kRcSwUp, 0, 100, 50, 0, 1, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  assert(g_test_robot.input.master_mode == kRobotModeRc);
  assert(g_test_robot.input.chassis_mode == kRobotChassisSeparate);
  assert(g_test_robot.input.vx_gimbal > 0.0f);
  assert(g_test_robot.input.yaw_delta > 0.0f);
  assert(g_test_robot.input.friction_enabled);
  assert(!g_test_robot.input.vision_aim_req);

  /* Switch SW2 Mid -> Up while SW1 stays Up: keep fire_armed and do not emit duplicate single-fire */
  HostAdvanceTick(2U);
  FeedDt7(0, 0, 0, 0, kRcSwUp, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  bool armed_after_mid = g_test_robot.fire_armed;
  HostAdvanceTick(2U);
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  assert(g_test_robot.fire_armed);
  HostAdvanceTick(2U);
  FeedDt7(0, 0, 0, 0, kRcSwUp, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  assert(g_test_robot.input.fire_single_pulse);
  g_test_robot.latched_single_fire = false;
  g_test_robot.input.fire_single_pulse = false;
  (void)armed_after_mid;

  HostAdvanceTick(2U);
  FeedDt7(0, 0, 0, 0, kRcSwUp, kRcSwUp, 0, 0, 0, 0, 0, 0U);
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  assert(g_test_robot.fire_armed);
  assert(g_test_robot.input.chassis_mode == kRobotChassisSeparate);
  assert(!g_test_robot.input.fire_single_pulse);
}

static void TestFrictionCoastOnlyNoActiveBrakingAndOnlineGate(void)
{
  SetupRobot();
  g_test_robot.tuning.shoot.friction_ramp_rise_rate = 600.0f;
  g_test_robot.tuning.shoot.friction_ramp_fall_rate = 800.0f;
  HostSetTick(100U);

  /* 1. Sync ramp at steady 650 rad/s (SW1 Down -> Mid) so frozen plant does not wind LESO z2 */
  float fric_rpm = RadSToRpm(g_test_robot.shoot_cfg.friction_omega);
  HostAdvanceTick(1U);
  FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, fric_rpm, 0.0f, 0.0f);
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());

  for (int t = 0; t < 10; ++t)
  {
    HostAdvanceTick(1U);
    FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, fric_rpm, 0.0f, 0.0f);
    FeedDt7(0, 0, 0, 0, kRcSwMid, kRcSwMid, 0, 0, 0, 0, 0, 0U);
    RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
    RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
    RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  }
  assert(g_test_robot.friction_ready);

  /* 2. Overspeed (720 > 650 rad/s): strictly zero negative braking current */
  float over_rpm = RadSToRpm(720.0f);
  HostAdvanceTick(1U);
  FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, over_rpm, 0.0f, 0.0f);
  FeedDt7(0, 0, 0, 0, kRcSwMid, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  assert(g_test_robot.friction_motors[kAppFrictionLeft].state.given_current >=
         0.0f);
  assert(NearF(g_test_robot.friction_motors[kAppFrictionLeft].state.given_current,
               0.0f, 1e-6f));
  assert(NearF(g_test_robot.friction_motors[kAppFrictionRight].state.given_current,
               0.0f, 1e-6f));
  assert(DecodeDjiSlot(s_can_log.friction_group.data, 0U) == 0);
  assert(DecodeDjiSlot(s_can_log.friction_group.data, 1U) == 0);

  /* 3. Command SW1 Down (with SW2 Mid): immediate 0 A coast-to-stop */
  HostAdvanceTick(1U);
  FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, fric_rpm, 0.0f, 0.0f);
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  assert(!g_test_robot.friction_ready);
  assert(!g_test_robot.friction_motors[kAppFrictionLeft].state.is_enabled);
  assert(!g_test_robot.friction_motors[kAppFrictionRight].state.is_enabled);
  assert(DecodeDjiSlot(s_can_log.friction_group.data, 0U) == 0);
  assert(DecodeDjiSlot(s_can_log.friction_group.data, 1U) == 0);

  /* 4. Re-enable while coasting at 400 rad/s -> ramp starts at ~400 rad/s, >= 0 A */
  float coast_rpm = RadSToRpm(400.0f);
  HostAdvanceTick(1U);
  FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, coast_rpm, 0.0f, 0.0f);
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  assert(NearF(g_test_robot.friction_ramp.value, 400.0f, 1.0f));

  HostAdvanceTick(1U);
  FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, coast_rpm, 0.0f, 0.0f);
  FeedDt7(0, 0, 0, 0, kRcSwMid, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  assert(g_test_robot.friction_ramp.value >= 400.0f - 1.0f);
  assert(g_test_robot.friction_ramp.value < 405.0f);
  assert(g_test_robot.friction_motors[kAppFrictionLeft].state.given_current >=
         0.0f);

  /* 5. Single friction wheel offline -> 0 A, no global E-STOP, auto-recovers */
  uint8_t rx[8];
  for (int t = 0; t < 20; ++t)
  {
    HostAdvanceTick(10U);
    FeedDt7(0, 0, 0, 0, kRcSwMid, kRcSwMid, 0, 0, 0, 0, 0, 0U);
    BuildDjiRxFrame(0U, (int16_t)coast_rpm, 0, 30U, rx);
    RobotCtrlOnCanRx(&g_test_robot, &s_fdcan3, 0x201U, rx);
    BuildDmRxFrame(0x01U, 1U, 0.0f, 0.0f, 0.0f, rx);
    RobotCtrlOnCanRx(&g_test_robot, &s_fdcan2, 0x11U, rx);
    BuildDmRxFrame(0x02U, 1U, 0.0f, 0.0f, 0.0f, rx);
    RobotCtrlOnCanRx(&g_test_robot, &s_fdcan3, 0x12U, rx);
    BuildDmRxFrame(0x03U, 1U, 0.0f, 0.0f, 0.0f, rx);
    RobotCtrlOnCanRx(&g_test_robot, &s_fdcan1, 0x13U, rx);
    RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
    RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
    RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  }
  assert(!PeripheralManagerIsEmergencyStopped());
  assert(!g_test_robot.friction_ready);
  assert(DecodeDjiSlot(s_can_log.friction_group.data, 0U) == 0);
  assert(DecodeDjiSlot(s_can_log.friction_group.data, 1U) == 0);

  HostAdvanceTick(10U);
  FeedAllMotorsNormal(0.0f, 0.0f, 0.0f, fric_rpm, 0.0f, 0.0f);
  FeedDt7(0, 0, 0, 0, kRcSwMid, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepShoot(&g_test_robot, &g_referee, 0.001f, HAL_GetTick());
  assert(g_test_robot.friction_motors[kAppFrictionLeft].state.is_enabled);
  assert(g_test_robot.friction_motors[kAppFrictionRight].state.is_enabled);
}

static void TestYawMitKdAndDisabledHardwareZero(void)
{
  SetupRobot();
  g_test_robot.tuning.gimbal.use_ladrc_vel_loop = false;
  g_test_robot.tuning.gimbal.yaw_mit_kd = 0.20f;
  g_test_robot.tuning.gimbal.yaw_vel_pid.kp = 0.55f;
  g_test_robot.tuning.gimbal.yaw_vel_pid.ki = 0.8f;
  g_test_robot.tuning.gimbal.yaw_torque_max = 3.5f;
  (void)PidSetGains(&g_test_robot.yaw_vel_pid, 0.55f, 0.8f, 0.0f);
  g_test_robot.yaw_vel_pid.output_max = 3.5f;

  HostSetTick(100U);
  uint8_t dm_rx[8];
  BuildDmRxFrame(0x01U, 0U, 0.0f, 0.0f, 0.0f, dm_rx);
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan2, 0x11U, dm_rx);
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwDown, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());

  /* Disabled state: yaw_save_hw_zero_req emits 0xFE once */
  g_test_robot.yaw_save_hw_zero_req = true;
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  assert(!g_test_robot.yaw_save_hw_zero_req);
  assert(IsDmSpecialCmd(s_can_log.dm_yaw.data, kDmMotorCommandZeroOffset));

  /* Transition through 0xFC Enable -> err=1 Enabled before checking MIT frame */
  HostAdvanceTick(10U);
  BuildDmRxFrame(0x01U, 0U, 0.0f, 0.0f, 0.0f, dm_rx);
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan2, 0x11U, dm_rx);
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  assert(IsDmSpecialCmd(s_can_log.dm_yaw.data, kDmMotorCommandEnable));

  /* Enabled state: MIT frame carries kp=0, kd>0 (~0.20), and ignores 0xFE */
  HostAdvanceTick(5U);
  BuildDmRxFrame(0x01U, 1U, 0.0f, 0.0f, 0.0f, dm_rx);
  RobotCtrlOnCanRx(&g_test_robot, &s_fdcan2, 0x11U, dm_rx);
  FeedDt7(0, 0, 0, 0, kRcSwDown, kRcSwMid, 0, 0, 0, 0, 0, 0U);
  RobotCtrlStepManager(&g_test_robot, &g_referee, HAL_GetTick());
  RobotCtrlParseInput(&g_test_robot, &g_dt7_object, 0.001f, HAL_GetTick());
  g_test_robot.yaw_save_hw_zero_req = true;
  RobotCtrlStepGimbal(&g_test_robot, 0.001f, HAL_GetTick());
  assert(!g_test_robot.yaw_save_hw_zero_req);
  assert(!IsDmSpecialCmd(s_can_log.dm_yaw.data, kDmMotorCommandZeroOffset));
  uint16_t kp_u =
      (uint16_t)(((uint16_t)(s_can_log.dm_yaw.data[3] & 0x0FU) << 8) |
                 s_can_log.dm_yaw.data[4]);
  uint16_t kd_u = (uint16_t)(((uint16_t)s_can_log.dm_yaw.data[5] << 4) |
                             (s_can_log.dm_yaw.data[6] >> 4));
  float kd_decoded = (float)kd_u * kDmMotorKdMax / 4095.0f;
  assert(kp_u == 0U);
  assert(NearF(kd_decoded, 0.20f, 0.005f));
}

int main(void)
{
  TestSafeStartupAndRcOffline();
  TestDm4310LifecycleAndPitchGravityFf();
  TestChassisKinematicsLadrcAndPowerLimit();
  TestImuYawCompensationAndFallback();
  TestShootFrictionHeatAndAntiJam();
  TestKeyMouseInputs();
  TestCanBusIsolationAndRouting();
  TestGimbalFrameRampPhaseLeadAndStickNorm();
  TestWheelDecouplingClearFaultFanoutAndMouseDropGuard();
  TestPitchSlopeGravityProjection();
  TestSingleShotWindowJamCapAndThermalDerating();
  TestRefereePowerPortGating();
  TestGimbalTdSmoothingAndSoftLimitFf();
  TestChassisOfflineWheelPowerBudgetIsolation();
  TestFrictionLadrcAccelFeedforward();
  TestPitch3DSideSlopeGravityProjection();
  TestGimbalLadrcVelocityLoopAndAccelFf();
  TestVisionAutoAimArbitrationAndFireControl();
  TestDialQuinticTrajectory();
  TestChassisYawJointPowerBudget();
  TestPitchGravityLinkageAndTdAccelFf();
  TestYawSoftLimitBlocksSpinAndClampsBothModes();
  TestEncoderOnlyFollowDecouplingNoRunaway();
  TestDt7OnlyNoKeyMouseMode();
  TestFrictionCoastOnlyNoActiveBrakingAndOnlineGate();
  TestYawMitKdAndDisabledHardwareZero();
  return 0;
}
