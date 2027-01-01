/**
 * @file app_robot.c
 * @brief 2027 重装工程机器人 FreeRTOS 任务入口与板级外设胶水实现
 */

#include "app_task.h"

#include <stddef.h>
#include <string.h>

#include "app_config.h"
#include "app_debug.h"
#include "app_protocol.h"
#include "app_referee.h"
#include "app_robot_ctrl.h"
#include "board_config.h"
#include "bsp_fdcan.h"
#include "bsp_iwdg.h"
#include "bsp_profile.h"
#include "dev_bmi088.h"
#include "dev_dji_dt7.h"
#include "dev_peripheral.h"
#include "stm32h7xx_hal.h"

// 整车控制主状态与 DWT 剖析对象驻留 0 等待周期 DTCMRAM，严禁放置于任务栈
#if defined(__arm__) || defined(__thumb__)
static RobotSystem g_robot __attribute__((section(".dtcmram")));
static ProfileObject g_profile_manager __attribute__((section(".dtcmram")));
static ProfileObject g_profile_gimbal __attribute__((section(".dtcmram")));
static ProfileObject g_profile_chassis __attribute__((section(".dtcmram")));
static ProfileObject g_profile_shoot __attribute__((section(".dtcmram")));
#else
static RobotSystem g_robot;
static ProfileObject g_profile_manager;
static ProfileObject g_profile_gimbal;
static ProfileObject g_profile_chassis;
static ProfileObject g_profile_shoot;
#endif

static uint32_t s_last_vision_tx_ms = 0U;
static bool s_has_vision_tx = false;

static bool RobotHalCanSend(void *bus, uint32_t std_id, const uint8_t data[8])
{
  if (bus == NULL || data == NULL)
  {
    return false;
  }
  return FdcanTransmit((FDCAN_HandleTypeDef *)bus, (uint8_t *)data, 8U, std_id);
}

static void Fdcan1RxCallback(uint32_t std_id, uint8_t *rx_buffer)
{
  RobotCtrlOnCanRx(&g_robot, &hfdcan1, std_id, rx_buffer);
}

static void Fdcan2RxCallback(uint32_t std_id, uint8_t *rx_buffer)
{
  RobotCtrlOnCanRx(&g_robot, &hfdcan2, std_id, rx_buffer);
}

static void Fdcan3RxCallback(uint32_t std_id, uint8_t *rx_buffer)
{
  RobotCtrlOnCanRx(&g_robot, &hfdcan3, std_id, rx_buffer);
}

/**
 * @brief 由 AppConfigInit() 调用：初始化整车控制对象、绑定三路 FDCAN 并登记守护对象
 */
void RobotAppHardwareInit(void)
{
  ProfileInit();
  ProfileReset(&g_profile_manager);
  ProfileReset(&g_profile_gimbal);
  ProfileReset(&g_profile_chassis);
  ProfileReset(&g_profile_shoot);
  s_last_vision_tx_ms = 0U;
  s_has_vision_tx = false;

  PeripheralManagerInit();

  RobotBusTxOps bus = {
      .send_can = RobotHalCanSend,
  };

  (void)RobotCtrlInit(&g_robot, &g_app_chassis_config, &g_app_gimbal_config,
                      &g_app_shoot_config, &g_app_motor_map,
                      &g_app_tuning_config, &bus);

  // DT7 遥控器作为全局关键外设（失联立即全局急停），裁判系统非关键
  (void)PeripheralManagerRegister(&g_dt7_object.guard, true);
  (void)PeripheralManagerRegister(&g_referee.guard, false);

  FdcanInit(&hfdcan1, Fdcan1RxCallback);
  FdcanInit(&hfdcan2, Fdcan2RxCallback);
  FdcanInit(&hfdcan3, Fdcan3RxCallback);
}

/**
 * @brief 初始化管理任务
 * @return 任务周期（ms）
 */
uint32_t ManagerTaskInit(void)
{
  (void)BspIwdgInit(500U);
  return g_app_task_config.manager_period_ms;
}

/**
 * @brief 执行管理任务（100 Hz 裁判解包、外设守护联锁、硬件喂狗）
 */
void ManagerTaskLoop(void)
{
  ProfileBegin(&g_profile_manager);
  RobotCtrlStepManager(&g_robot, &g_referee, HAL_GetTick());
  BspIwdgFeed();
  ProfileEnd(&g_profile_manager);
}

/**
 * @brief 初始化云台任务（底盘板载 BMI088 IMU + 恒温控制）
 * @return 任务周期（ms）
 */
uint32_t GimbalTaskInit(void)
{
  float dt = AppTaskGetPeriodSec(kAppTaskGimbal);
  if (dt <= 0.0f)
  {
    dt = (float)g_app_task_config.gimbal_period_ms * 0.001f;
  }

  Bmi088ImuConfig imu_cfg;
  Bmi088ImuConfigInit(&imu_cfg, dt);
  imu_cfg.cs_pins.accel_cs_port = BMI088_ACCEL_CS_GPIO_Port;
  imu_cfg.cs_pins.accel_cs_pin = BMI088_ACCEL_CS_Pin;
  imu_cfg.cs_pins.gyro_cs_port = BMI088_GYRO_CS_GPIO_Port;
  imu_cfg.cs_pins.gyro_cs_pin = BMI088_GYRO_CS_Pin;

  uint16_t temp_divider = (g_app_tuning_config.imu.temp_read_divider > 0U)
                              ? g_app_tuning_config.imu.temp_read_divider
                              : 50U;
  float heater_dt = dt * (float)temp_divider;

  PidConfig heater_pid_cfg = {
      .kp = 0.20f,
      .ki = 0.02f,
      .kd = 0.0f,
      .sampling_time = heater_dt,
      .inv_dt = (heater_dt > 0.0f) ? (1.0f / heater_dt) : 20.0f,
      .is_antiwindup_enabled = true,
      .output_max = 0.90f,
      .integral_max = 0.40f,
  };
  imu_cfg.is_heater_enabled = true;
  imu_cfg.heater_pid_config = &heater_pid_cfg;
  imu_cfg.heater_htim = &htim3;
  imu_cfg.heater_channel = TIM_CHANNEL_4;
  imu_cfg.heater_target_temperature = 45.0f;
  imu_cfg.is_auto_calibrate_enabled = true;
  imu_cfg.calibration_sample_count = 400U;
  imu_cfg.calibration_sample_delay_ms = 1U;
  imu_cfg.is_init_euler_from_accel_enabled = true;

  memcpy(imu_cfg.lever_arm, g_app_tuning_config.imu.lever_arm,
         sizeof(imu_cfg.lever_arm));
  imu_cfg.lever_arm_diff_lpf = g_app_tuning_config.imu.lever_arm_diff_lpf;
  imu_cfg.install_matrix = g_app_tuning_config.imu.use_install_matrix
                               ? g_app_tuning_config.imu.install_matrix
                               : NULL;
  imu_cfg.temp_read_divider = g_app_tuning_config.imu.temp_read_divider;
  imu_cfg.heater_warmup_timeout_ms =
      g_app_tuning_config.imu.heater_warmup_timeout_ms;
  imu_cfg.heater_warmup_tolerance_c =
      g_app_tuning_config.imu.heater_warmup_tolerance_c;
  imu_cfg.is_zupt_enabled = g_app_tuning_config.imu.enable_zupt;

  // 若开机标定因轻微晃动失败，使用 HAL_Delay 退避重试（避免 osDelay 让渡给低优先级 Manager 启动 IWDG）
  const uint8_t kMaxImuInitAttempts = 3U;
  Bmi088Status imu_status = kBmi088NoSensor;
  for (uint8_t attempt = 0U; attempt < kMaxImuInitAttempts; ++attempt)
  {
    imu_status = Bmi088ImuInit(&g_bmi088, &hspi2, &imu_cfg);
    if (imu_status != kBmi088CalibrateMotionError)
    {
      break;
    }
    if ((attempt + 1U) < kMaxImuInitAttempts)
    {
      BspIwdgFeed();
      HAL_Delay(150U);
    }
  }
  (void)imu_status;
  (void)PeripheralManagerRegister(&g_bmi088.guard, false);

  return g_app_task_config.gimbal_period_ms;
}

/**
 * @brief 执行云台任务（1 kHz IMU 姿态更新 + 输入解析 + 云台控制）
 */
void GimbalTaskLoop(void)
{
  ProfileBegin(&g_profile_gimbal);
  float dt = AppTaskGetCurrentPeriodSec();
  uint32_t now_ms = HAL_GetTick();

  if (g_bmi088.is_inited && !PeripheralIsFault(&g_bmi088.guard))
  {
    (void)Bmi088ImuUpdate(&g_bmi088);
  }
  RobotCtrlUpdateImuSnapshot(&g_robot, &g_bmi088);
  RobotCtrlParseInput(&g_robot, &g_dt7_object, dt, now_ms);

  if (g_app_tuning_config.vision.enabled)
  {
    VisionToGimbal vraw = {0};
    bool v_ok = VisionProtocolSampleCommand(
        &vraw, g_app_tuning_config.vision.max_extrapolate_s);
    RobotVisionCommand vcmd = {
        .valid = v_ok,
        .mode = vraw.mode,
        .yaw = vraw.yaw,
        .yaw_velocity = vraw.yaw_velocity,
        .yaw_acceleration = vraw.yaw_acceleration,
        .pitch = vraw.pitch,
        .pitch_velocity = vraw.pitch_velocity,
        .pitch_acceleration = vraw.pitch_acceleration,
        .fire_rate_hz = vraw.fire_rate_hz,
    };
    RobotCtrlUpdateVisionCommand(&g_robot, &vcmd);
  }

  (void)DebugProtocolProcessRx(&g_robot);
  RobotCtrlStepGimbal(&g_robot, dt, now_ms);

  if (g_app_tuning_config.vision.enabled)
  {
    uint32_t vtx_period = g_app_tuning_config.vision.tx_period_ms;
    if (vtx_period == 0U)
    {
      vtx_period = 2U;
    }
    if (!s_has_vision_tx ||
        (uint32_t)(now_ms - s_last_vision_tx_ms) >= vtx_period)
    {
      RobotVisionUplinkState up = {0};
      if (RobotCtrlBuildVisionState(&g_robot, &g_referee, &up))
      {
        VisionProtocolUpdateGimbalState(up.mode, up.q, up.yaw, up.yaw_velocity,
                                        up.pitch, up.pitch_velocity,
                                        up.bullet_speed, up.bullet_count);
        VisionProtocolTransmitGimbalState();
        s_last_vision_tx_ms = now_ms;
        s_has_vision_tx = true;
      }
    }
  }

  (void)DebugProtocolStepTx(&g_robot, &g_bmi088, &g_dt7_object, &g_referee,
                            now_ms);
  ProfileEnd(&g_profile_gimbal);
}

/**
 * @brief 初始化底盘任务
 * @return 任务周期（ms）
 */
uint32_t ChassisTaskInit(void)
{
  return g_app_task_config.chassis_period_ms;
}

/**
 * @brief 执行底盘任务（1 kHz 麦轮解算 + LADRC + 裁判功率分配）
 */
void ChassisTaskLoop(void)
{
  ProfileBegin(&g_profile_chassis);
  float dt = AppTaskGetCurrentPeriodSec();
  RobotCtrlStepChassis(&g_robot, &g_referee, dt, HAL_GetTick());
  ProfileEnd(&g_profile_chassis);
}

/**
 * @brief 初始化发射任务
 * @return 任务周期（ms）
 */
uint32_t ShootTaskInit(void)
{
  return g_app_task_config.shoot_period_ms;
}

/**
 * @brief 执行发射任务（1 kHz 无减速箱 M3508 摩擦轮 + DM4310 拨弹盘）
 */
void ShootTaskLoop(void)
{
  ProfileBegin(&g_profile_shoot);
  float dt = AppTaskGetCurrentPeriodSec();
  RobotCtrlStepShoot(&g_robot, &g_referee, dt, HAL_GetTick());
  ProfileEnd(&g_profile_shoot);
}
