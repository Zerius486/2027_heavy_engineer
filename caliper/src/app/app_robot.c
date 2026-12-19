/**
 * @file app_robot.c
 * @brief 2027 重装工程机器人 FreeRTOS 任务入口与板级外设胶水实现
 */

#include "app_task.h"

#include <stddef.h>

#include "app_config.h"
#include "app_referee.h"
#include "app_robot_ctrl.h"
#include "board_config.h"
#include "bsp_fdcan.h"
#include "bsp_iwdg.h"
#include "dev_bmi088.h"
#include "dev_dji_dt7.h"
#include "dev_peripheral.h"
#include "stm32h7xx_hal.h"

// 整车控制主状态静态驻留 BSS，严禁放置于任务栈
static RobotSystem g_robot;

static bool RobotHalCanSend(void *bus, uint32_t std_id, const uint8_t data[8])
{
  if (bus == NULL || data == NULL)
  {
    return false;
  }
  return FdcanTransmit((FDCAN_HandleTypeDef *)bus, (uint8_t *)data, 8U, std_id);
}

static void ChassisFdcanRxCallback(uint32_t std_id, uint8_t *rx_buffer)
{
  RobotCtrlOnChassisCanRx(&g_robot, std_id, rx_buffer);
}

static void GimbalFdcanRxCallback(uint32_t std_id, uint8_t *rx_buffer)
{
  RobotCtrlOnGimbalCanRx(&g_robot, std_id, rx_buffer);
}

static void ShootFdcanRxCallback(uint32_t std_id, uint8_t *rx_buffer)
{
  RobotCtrlOnShootCanRx(&g_robot, std_id, rx_buffer);
}

/**
 * @brief 由 AppConfigInit() 调用：初始化整车控制对象、绑定三路 FDCAN 并登记守护对象
 */
void RobotAppHardwareInit(void)
{
  PeripheralManagerInit();

  RobotBusTxOps bus = {
      .send_can = RobotHalCanSend,
      .chassis_can = &hfdcan1,
      .gimbal_can = &hfdcan2,
      .shoot_can = &hfdcan3,
  };

  (void)RobotCtrlInit(&g_robot, &g_app_chassis_config, &g_app_gimbal_config,
                      &g_app_shoot_config, &g_app_motor_map,
                      &g_app_tuning_config, &bus);

  // DT7 遥控器作为全局关键外设（失联立即全局急停），裁判系统非关键
  (void)PeripheralManagerRegister(&g_dt7_object.guard, true);
  (void)PeripheralManagerRegister(&g_referee.guard, false);

  FdcanInit(&hfdcan1, ChassisFdcanRxCallback);
  FdcanInit(&hfdcan2, GimbalFdcanRxCallback);
  FdcanInit(&hfdcan3, ShootFdcanRxCallback);
}

/**
 * @brief 初始化管理任务
 * @return 任务周期（ms）
 */
uint32_t ManagerTaskInit(void)
{
  PeripheralManagerInit();
  (void)BspIwdgInit(500U);
  return g_app_task_config.manager_period_ms;
}

/**
 * @brief 执行管理任务（100 Hz 裁判解包、外设守护联锁、硬件喂狗）
 */
void ManagerTaskLoop(void)
{
  RobotCtrlStepManager(&g_robot, &g_referee, HAL_GetTick());
  BspIwdgFeed();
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

  PidConfig heater_pid_cfg = {
      .kp = 0.20f,
      .ki = 0.02f,
      .kd = 0.0f,
      .sampling_time = dt,
      .inv_dt = (dt > 0.0f) ? (1.0f / dt) : 1000.0f,
      .is_antiwindup_enabled = true,
      .output_max = 0.90f,
      .integral_max = 20.0f,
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

  // 若 BMI088 初始化失败，触发非关键故障态；Yaw 将自动回退编码器模式运行
  (void)Bmi088ImuInit(&g_bmi088, &hspi2, &imu_cfg);
  (void)PeripheralManagerRegister(&g_bmi088.guard, false);

  return g_app_task_config.gimbal_period_ms;
}

/**
 * @brief 执行云台任务（1 kHz IMU 姿态更新 + 输入解析 + 云台控制）
 */
void GimbalTaskLoop(void)
{
  float dt = AppTaskGetCurrentPeriodSec();
  uint32_t now_ms = HAL_GetTick();

  if (g_bmi088.is_inited)
  {
    (void)Bmi088ImuUpdate(&g_bmi088);
  }
  RobotCtrlUpdateImuSnapshot(&g_robot, &g_bmi088);
  RobotCtrlParseInput(&g_robot, &g_dt7_object, dt, now_ms);
  RobotCtrlStepGimbal(&g_robot, dt, now_ms);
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
  float dt = AppTaskGetCurrentPeriodSec();
  RobotCtrlStepChassis(&g_robot, &g_referee, dt, HAL_GetTick());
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
  float dt = AppTaskGetCurrentPeriodSec();
  RobotCtrlStepShoot(&g_robot, &g_referee, dt, HAL_GetTick());
}
