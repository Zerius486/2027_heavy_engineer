/**
 * @file app_robot_ctrl.c
 * @brief 2027 重装工程机器人控制纯 C11 核心实现
 */

#include "app_robot_ctrl.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "alg_conversion.h"
#include "app_task.h"
#include "bsp_critical.h"

static float SafeRatio(float ratio)
{
  return (isfinite(ratio) && ratio > 0.0f) ? ratio : 1.0f;
}

static int8_t NormalizeDir(float dir)
{
  return (dir < 0.0f) ? -1 : 1;
}

static float NormalizeStick(int16_t raw, int16_t deadband, float full_scale)
{
  if (full_scale <= 0.0f)
  {
    return 0.0f;
  }
  int32_t abs_raw = (raw < 0) ? -(int32_t)raw : (int32_t)raw;
  if (abs_raw <= (int32_t)deadband)
  {
    return 0.0f;
  }
  float denom = full_scale - (float)deadband;
  if (denom <= 0.0f)
  {
    return 0.0f;
  }
  float mag = ((float)abs_raw - (float)deadband) / denom;
  float sign = (raw < 0) ? -1.0f : 1.0f;
  return MathClamp(sign * mag, -1.0f, 1.0f);
}

static bool SendCanFrame(const RobotBusTxOps *bus, void *can_handle,
                         uint32_t std_id, const uint8_t data[8])
{
  if (bus == NULL || bus->send_can == NULL || can_handle == NULL ||
      data == NULL)
  {
    return false;
  }
  return bus->send_can(can_handle, std_id, data);
}

static void ResetCascadePid(PidObject *pos_pid, PidObject *vel_pid)
{
  PidReset(pos_pid);
  PidReset(vel_pid);
}

static float ComputeCascadeTorque(PidObject *pos_pid, PidObject *vel_pid,
                                  float pos_target, float pos_feedback,
                                  float vel_feedback, float omega_ff,
                                  float torque_ff, float torque_max)
{
  float vel_target = PidCalculate(pos_pid, pos_target, pos_feedback);
  if (isfinite(omega_ff))
  {
    vel_target += omega_ff;
  }
  float raw_torque = PidCalculate(vel_pid, vel_target, vel_feedback);
  if (isfinite(torque_ff))
  {
    raw_torque += torque_ff;
  }
  float limit = (isfinite(torque_max) && torque_max > 0.0f) ? torque_max : 0.0f;
  float clamped = MathClamp(raw_torque, -limit, limit);
  if (clamped != raw_torque && vel_pid->is_antiwindup_enabled &&
      vel_pid->inv_dt > 0.0f)
  {
    PidTrackOutput(vel_pid, clamped - raw_torque, vel_pid->inv_dt);
  }
  return clamped;
}

/**
 * @brief 统一管理单台 DM4310 电机上电探测、清错、使能与 MIT 纯力矩下发
 * @return true 当前处于闭环使能且已发送有效力矩帧
 */
static bool ServiceDmMotor(RobotSystem *sys, DmMotor *motor,
                           RobotDmTxTracker *tracker, void *can_bus,
                           bool active, bool clear_fault_req,
                           float torque_cmd, uint32_t now_ms)
{
  if (sys == NULL || motor == NULL || tracker == NULL)
  {
    return false;
  }

  const AppGimbalControlConfig *gcfg = &sys->tuning.gimbal;
  uint8_t tx_data[8] = {0};
  uint32_t tx_id = DmMotorTxId(motor);
  PeripheralState state = motor->guard.state;

  // 1. 硬件故障态：按请求或低频周期发送 0xFB 清错帧，禁止发送力矩
  if (state == kPeripheralStateFault)
  {
    tracker->was_enabled = false;
    if (clear_fault_req || !tracker->has_clear_tx ||
        (uint32_t)(now_ms - tracker->last_clear_err_ms) >=
            gcfg->dm_clear_err_retry_ms)
    {
      tracker->last_clear_err_ms = now_ms;
      tracker->has_clear_tx = true;
      DmMotorPackClearError(motor, tx_data);
      (void)SendCanFrame(&sys->bus, can_bus, tx_id, tx_data);
    }
    return false;
  }

  // 2. 未初始化、握手自检或离线态：按探测周期发送 0xFD 失能查询帧唤醒电机反馈
  if (state == kPeripheralStateUninit || state == kPeripheralStateProbing ||
      state == kPeripheralStateOffline)
  {
    tracker->was_enabled = false;
    if (!tracker->has_probe_tx ||
        (uint32_t)(now_ms - tracker->last_probe_ms) >=
            gcfg->dm_probe_period_ms)
    {
      tracker->last_probe_ms = now_ms;
      tracker->has_probe_tx = true;
      DmMotorPackDisable(motor, tx_data);
      (void)SendCanFrame(&sys->bus, can_bus, tx_id, tx_data);
    }
    return false;
  }

  // 3. 安全失能或全局急停态：发送 0xFD 退出电机模式并保持零输出
  if (!active || PeripheralManagerIsEmergencyStopped())
  {
    if (tracker->was_enabled || PeripheralIsEnabled(&motor->guard) ||
        !tracker->has_disable_tx ||
        (uint32_t)(now_ms - tracker->last_disable_ms) >=
            gcfg->dm_safe_disable_period_ms)
    {
      tracker->last_disable_ms = now_ms;
      tracker->has_disable_tx = true;
      DmMotorPackDisable(motor, tx_data);
      (void)SendCanFrame(&sys->bus, can_bus, tx_id, tx_data);
    }
    tracker->was_enabled = false;
    return false;
  }

  // 4. 就绪待命态：周期发送 0xFC 使能帧等待进入使能态
  if (state == kPeripheralStateDisabled)
  {
    tracker->was_enabled = false;
    if (!tracker->has_enable_tx ||
        (uint32_t)(now_ms - tracker->last_enable_ms) >=
            gcfg->dm_enable_retry_ms)
    {
      tracker->last_enable_ms = now_ms;
      tracker->has_enable_tx = true;
      DmMotorPackEnable(motor, tx_data);
      (void)SendCanFrame(&sys->bus, can_bus, tx_id, tx_data);
    }
    return false;
  }

  // 5. 闭环使能态：以 MIT 纯力矩模式（kp=0, kd=0）发送计算力矩
  if (state == kPeripheralStateEnabled)
  {
    motor->state.kp = 0.0f;
    motor->state.kd = 0.0f;
    float safe_torque = isfinite(torque_cmd) ? torque_cmd : 0.0f;
    DmMotorSetMitTarget(motor, 0.0f, 0.0f, safe_torque);
    DmMotorPackMit(motor, tx_data);
    (void)SendCanFrame(&sys->bus, can_bus, tx_id, tx_data);
    tracker->was_enabled = true;
    return true;
  }

  return false;
}

static bool InitDjiLadrcMotor(DjiMotor *motor, const AppMotorConfig *mcfg,
                              const DjiMotorLadrcConfig *lcfg,
                              AppTaskId task_id)
{
  if (!DjiMotorInitLadrc(motor, kDjiMotorM3508, kDjiMotorModeSpeed, lcfg))
  {
    return false;
  }
  motor->state.id = mcfg->rx_id;
  DjiMotorSetDirection(motor, NormalizeDir(mcfg->direction));
  (void)AppTaskBindPeriod(task_id, DjiMotorLadrcPeriodCallback, motor);
  return PeripheralManagerRegister(&motor->guard, false);
}

static bool InitDmMitMotor(DmMotor *motor, const AppMotorConfig *mcfg)
{
  DmMotorInit(motor, kDmMotorTypeJ4310, kDmMotorModeMit, mcfg->tx_id,
              mcfg->rx_id);
  DmMotorSetDirection(motor, NormalizeDir(mcfg->direction));
  return PeripheralManagerRegister(&motor->guard, false);
}

bool RobotCtrlInit(RobotSystem *sys, const AppChassisConfig *chassis_cfg,
                   const AppGimbalConfig *gimbal_cfg,
                   const AppShootConfig *shoot_cfg,
                   const AppRobotMotorMap *motor_map,
                   const AppRobotTuningConfig *tuning,
                   const RobotBusTxOps *bus)
{
  if (sys == NULL || chassis_cfg == NULL || gimbal_cfg == NULL ||
      shoot_cfg == NULL || motor_map == NULL || tuning == NULL || bus == NULL)
  {
    return false;
  }
  if (!isfinite(chassis_cfg->wheel_radius) || chassis_cfg->wheel_radius <= 0.0f ||
      !isfinite(chassis_cfg->params.lx) || !isfinite(chassis_cfg->params.ly))
  {
    return false;
  }

  memset(sys, 0, sizeof(*sys));
  sys->chassis_cfg = *chassis_cfg;
  sys->gimbal_cfg = *gimbal_cfg;
  sys->shoot_cfg = *shoot_cfg;
  sys->motor_map = *motor_map;
  sys->tuning = *tuning;
  sys->bus = *bus;

  sys->prev_sw1 = kRcSwDown;
  sys->prev_sw2 = kRcSwDown;
  sys->kb_chassis_mode = kRobotChassisFollow;

  // 1. 初始化底盘 4×M3508（1 阶 LADRC）
  for (uint8_t i = 0U; i < (uint8_t)kAppWheelCount; ++i)
  {
    if (!InitDjiLadrcMotor(&sys->chassis_motors[i], &sys->motor_map.chassis[i],
                           &sys->tuning.chassis.wheel_ladrc,
                           kAppTaskChassis))
    {
      return false;
    }
  }

  // 2. 初始化云台 Yaw / Pitch DM4310（MIT 纯力矩模式）
  if (!InitDmMitMotor(&sys->yaw_motor, &sys->motor_map.gimbal_yaw) ||
      !InitDmMitMotor(&sys->pitch_motor, &sys->motor_map.gimbal_pitch))
  {
    return false;
  }

  // 3. 初始化发射 2×无减速箱 M3508（1 阶 LADRC）与拨弹盘 DM4310（MIT 纯力矩）
  for (uint8_t i = 0U; i < (uint8_t)kAppFrictionCount; ++i)
  {
    if (!InitDjiLadrcMotor(&sys->friction_motors[i],
                           &sys->motor_map.shoot_friction[i],
                           &sys->tuning.shoot.friction_ladrc,
                           kAppTaskShoot))
    {
      return false;
    }
  }
  if (!InitDmMitMotor(&sys->dial_motor, &sys->motor_map.shoot_dial))
  {
    return false;
  }

  // 4. 初始化底盘运动学与功率预算控制器
  ChassisInit(&sys->kinetics, sys->chassis_cfg.type);
  ChassisSetParams(&sys->kinetics, sys->chassis_cfg.params.lx,
                   sys->chassis_cfg.params.ly);
  if (!PowerBudgetInit(&sys->power_budget, &sys->tuning.chassis.power_budget))
  {
    return false;
  }

  // 5. 初始化各 PID 与云台前馈控制器
  PidInit(&sys->follow_pid, &sys->tuning.chassis.follow_pid);
  PidInit(&sys->yaw_pos_pid, &sys->tuning.gimbal.yaw_pos_pid);
  PidInit(&sys->yaw_vel_pid, &sys->tuning.gimbal.yaw_vel_pid);
  PidInit(&sys->pitch_pos_pid, &sys->tuning.gimbal.pitch_pos_pid);
  PidInit(&sys->pitch_vel_pid, &sys->tuning.gimbal.pitch_vel_pid);
  PidInit(&sys->dial_pos_pid, &sys->tuning.shoot.dial_pos_pid);
  PidInit(&sys->dial_vel_pid, &sys->tuning.shoot.dial_vel_pid);

  GimbalFeedforwardInit(&sys->yaw_ff, &sys->tuning.gimbal.yaw_ff);
  GimbalFeedforwardInit(&sys->pitch_ff, &sys->tuning.gimbal.pitch_ff);

  sys->initialized = true;
  return true;
}

void RobotCtrlOnCanRx(RobotSystem *sys, const void *can_bus, uint32_t std_id,
                      uint8_t rx_data[8])
{
  if (sys == NULL || !sys->initialized || can_bus == NULL || rx_data == NULL)
  {
    return;
  }

  for (uint8_t i = 0U; i < (uint8_t)kAppWheelCount; ++i)
  {
    if (can_bus == (const void *)sys->motor_map.chassis[i].hfdcan &&
        std_id == sys->motor_map.chassis[i].rx_id)
    {
      DjiMotorUpdate(&sys->chassis_motors[i], rx_data);
      return;
    }
  }

  for (uint8_t i = 0U; i < (uint8_t)kAppFrictionCount; ++i)
  {
    if (can_bus == (const void *)sys->motor_map.shoot_friction[i].hfdcan &&
        std_id == sys->motor_map.shoot_friction[i].rx_id)
    {
      DjiMotorUpdate(&sys->friction_motors[i], rx_data);
      return;
    }
  }

  if (can_bus == (const void *)sys->motor_map.gimbal_yaw.hfdcan &&
      std_id == sys->yaw_motor.state.master_id)
  {
    DmMotorUpdate(&sys->yaw_motor, rx_data);
    return;
  }

  if (can_bus == (const void *)sys->motor_map.gimbal_pitch.hfdcan &&
      std_id == sys->pitch_motor.state.master_id)
  {
    DmMotorUpdate(&sys->pitch_motor, rx_data);
    return;
  }

  if (can_bus == (const void *)sys->motor_map.shoot_dial.hfdcan &&
      std_id == sys->dial_motor.state.master_id)
  {
    DmMotorUpdate(&sys->dial_motor, rx_data);
  }
}

void RobotCtrlUpdateImuSnapshot(RobotSystem *sys, const Bmi088Object *imu)
{
  if (sys == NULL || !sys->initialized)
  {
    return;
  }

  bool imu_ok = (imu != NULL) && imu->is_inited && imu->is_imu_enabled &&
                imu->is_data_ready && PeripheralIsOnline(&imu->guard) &&
                !PeripheralIsFault(&imu->guard) && isfinite(imu->euler.yaw) &&
                isfinite(imu->corrected_gyro[2]) &&
                isfinite(imu->gyro_bias[2]);

  if (!imu_ok)
  {
    uint32_t primask = BspEnterCritical();
    sys->imu.valid = false;
    sys->imu.chassis_yaw_rate = 0.0f;
    sys->imu_yaw_inited = false;
    BspExitCritical(primask);
    return;
  }

  float raw_yaw = imu->euler.yaw;
  float yaw_rate = imu->corrected_gyro[2] - imu->gyro_bias[2];
  float roll = isfinite(imu->euler.roll) ? imu->euler.roll : 0.0f;
  float pitch = isfinite(imu->euler.pitch) ? imu->euler.pitch : 0.0f;

  uint32_t primask = BspEnterCritical();
  if (!sys->imu_yaw_inited)
  {
    sys->imu_continuous_yaw = (double)raw_yaw;
    sys->imu_prev_yaw = raw_yaw;
    sys->imu_yaw_inited = true;
  }
  else
  {
    float delta = MathWrapPi(raw_yaw - sys->imu_prev_yaw);
    sys->imu_continuous_yaw += (double)delta;
    sys->imu_prev_yaw = raw_yaw;
  }
  sys->imu.valid = true;
  sys->imu.chassis_yaw_continuous = (float)sys->imu_continuous_yaw;
  sys->imu.chassis_yaw_rate = yaw_rate;
  sys->imu.chassis_roll = roll;
  sys->imu.chassis_pitch = pitch;
  BspExitCritical(primask);
}

void RobotCtrlParseInput(RobotSystem *sys, const Dt7Object *dt7, float dt,
                         uint32_t now_ms)
{
  if (sys == NULL || !sys->initialized || !isfinite(dt) || dt <= 0.0f)
  {
    return;
  }

  Dt7Object rc_copy = {0};
  if (dt7 != NULL)
  {
    uint32_t primask = BspEnterCritical();
    rc_copy = *dt7;
    BspExitCritical(primask);
  }

  const AppInputConfig *icfg = &sys->tuning.input;
  RobotInputCommand cmd = {0};

  bool rc_safe = (dt7 == NULL) || !PeripheralIsReady(&rc_copy.guard) ||
                 SwitchIsDown(rc_copy.rocker.sw2) ||
                 PeripheralManagerIsEmergencyStopped();

  if (rc_safe)
  {
    cmd.master_mode = kRobotModeSafe;
    cmd.chassis_mode = kRobotChassisDisabled;
    sys->fire_armed = false;
    sys->fire_hold_timing = false;
    sys->kb_friction_on = false;
    sys->latched_single_fire = false;
    sys->latched_manual_unjam = false;
    sys->latched_clear_fault = false;

    uint32_t primask = BspEnterCritical();
    sys->input = cmd;
    BspExitCritical(primask);

    sys->prev_sw1 = rc_copy.rocker.sw1;
    sys->prev_sw2 = rc_copy.rocker.sw2;
    sys->prev_key_q = rc_copy.key.q;
    sys->prev_key_e = rc_copy.key.e;
    sys->prev_key_f = rc_copy.key.f;
    sys->prev_key_r = rc_copy.key.r;
    sys->prev_mouse_l = rc_copy.mouse.l;
    return;
  }

  if (SwitchIsMid(rc_copy.rocker.sw2))
  {
    // 遥控器模式（SW2 中位）
    cmd.master_mode = kRobotModeRc;
    if (sys->prev_sw2 != kRcSwMid)
    {
      // 刚进入遥控器模式时，若 SW1 已在上位则锁定发射，防止切档误发
      sys->fire_armed = !SwitchIsUp(rc_copy.rocker.sw1);
      sys->fire_hold_timing = false;
    }

    float nx = NormalizeStick(rc_copy.rocker.ch3, icfg->stick_deadband,
                              icfg->stick_full_scale);
    float ny = -NormalizeStick(rc_copy.rocker.ch2, icfg->stick_deadband,
                               icfg->stick_full_scale);
    float nyaw = -NormalizeStick(rc_copy.rocker.ch0, icfg->stick_deadband,
                                 icfg->stick_full_scale);
    float npitch = NormalizeStick(rc_copy.rocker.ch1, icfg->stick_deadband,
                                  icfg->stick_full_scale);

    cmd.vx_gimbal = nx * sys->chassis_cfg.max_speed;
    cmd.vy_gimbal = ny * sys->chassis_cfg.max_speed;
    cmd.yaw_delta = nyaw * icfg->rc_yaw_rate_max * dt;
    cmd.pitch_delta = npitch * icfg->rc_pitch_rate_max * dt;

    cmd.chassis_mode =
        (rc_copy.rocker.wheel > icfg->wheel_spin_threshold ||
         rc_copy.rocker.wheel < -icfg->wheel_spin_threshold)
            ? kRobotChassisSpin
            : kRobotChassisFollow;

    if (SwitchIsDown(rc_copy.rocker.sw1))
    {
      cmd.friction_enabled = false;
      sys->fire_armed = true;
      sys->fire_hold_timing = false;
    }
    else if (SwitchIsMid(rc_copy.rocker.sw1))
    {
      cmd.friction_enabled = true;
      sys->fire_armed = true;
      sys->fire_hold_timing = false;
    }
    else if (SwitchIsUp(rc_copy.rocker.sw1))
    {
      cmd.friction_enabled = true;
      if (sys->fire_armed)
      {
        if (sys->prev_sw1 != kRcSwUp)
        {
          sys->latched_single_fire = true;
          sys->fire_hold_timing = true;
          sys->fire_hold_start_ms = now_ms;
        }
        else if (sys->fire_hold_timing &&
                 (uint32_t)(now_ms - sys->fire_hold_start_ms) >=
                     icfg->burst_hold_ms)
        {
          cmd.fire_burst_hold = true;
        }
      }
    }

    if (rc_copy.rocker.wheel < -icfg->wheel_spin_threshold &&
        sys->prev_sw1 == kRcSwDown && SwitchIsDown(rc_copy.rocker.sw1))
    {
      // 下位时拨轮向下：可触发清错自愈（非强制）
      sys->latched_clear_fault = true;
    }
  }
  else
  {
    // 键鼠模式（SW2 上位）
    cmd.master_mode = kRobotModeKeyMouse;
    if (sys->prev_sw2 != kRcSwUp)
    {
      sys->fire_armed = (rc_copy.mouse.l == 0U);
      sys->fire_hold_timing = false;
      if (sys->kb_chassis_mode == kRobotChassisDisabled)
      {
        sys->kb_chassis_mode = kRobotChassisFollow;
      }
    }

    // Q: 跟随 <-> 小陀螺; E: 跟随 <-> 分离
    if (rc_copy.key.q != 0U && sys->prev_key_q == 0U)
    {
      sys->kb_chassis_mode = (sys->kb_chassis_mode == kRobotChassisSpin)
                                 ? kRobotChassisFollow
                                 : kRobotChassisSpin;
    }
    if (rc_copy.key.e != 0U && sys->prev_key_e == 0U)
    {
      sys->kb_chassis_mode = (sys->kb_chassis_mode == kRobotChassisSeparate)
                                 ? kRobotChassisFollow
                                 : kRobotChassisSeparate;
    }
    if (rc_copy.key.f != 0U && sys->prev_key_f == 0U)
    {
      sys->kb_friction_on = !sys->kb_friction_on;
    }
    if (rc_copy.key.r != 0U && sys->prev_key_r == 0U)
    {
      sys->latched_manual_unjam = true;
      sys->latched_clear_fault = true;
    }

    float speed_scale = icfg->kb_normal_speed_scale;
    if (rc_copy.key.shift != 0U)
    {
      speed_scale = icfg->kb_boost_speed_scale;
    }
    else if (rc_copy.key.ctrl != 0U)
    {
      speed_scale = icfg->kb_slow_speed_scale;
    }

    float move_x = (float)((int16_t)rc_copy.key.w - (int16_t)rc_copy.key.s);
    float move_y = (float)((int16_t)rc_copy.key.a - (int16_t)rc_copy.key.d);
    float norm = sqrtf(move_x * move_x + move_y * move_y);
    if (norm > 1.0f)
    {
      move_x /= norm;
      move_y /= norm;
    }

    cmd.chassis_mode = sys->kb_chassis_mode;
    cmd.vx_gimbal = move_x * sys->chassis_cfg.max_speed * speed_scale;
    cmd.vy_gimbal = move_y * sys->chassis_cfg.max_speed * speed_scale;

    float aim_scale = (rc_copy.mouse.r != 0U) ? icfg->mouse_precision_scale : 1.0f;
    cmd.yaw_delta = -(float)rc_copy.mouse.x * icfg->mouse_yaw_sens * aim_scale;
    cmd.pitch_delta =
        (float)rc_copy.mouse.y * icfg->mouse_pitch_sens * icfg->mouse_pitch_dir *
        aim_scale;

    cmd.friction_enabled = sys->kb_friction_on;
    if (rc_copy.mouse.l == 0U)
    {
      sys->fire_armed = true;
      sys->fire_hold_timing = false;
    }
    else if (sys->fire_armed)
    {
      if (sys->prev_mouse_l == 0U)
      {
        sys->latched_single_fire = true;
        sys->fire_hold_timing = true;
        sys->fire_hold_start_ms = now_ms;
      }
      else if (sys->fire_hold_timing &&
               (uint32_t)(now_ms - sys->fire_hold_start_ms) >=
                   icfg->burst_hold_ms)
      {
        cmd.fire_burst_hold = true;
      }
    }
  }

  // 将边沿脉冲锁存并发布，确保不同周期任务（如 Shoot 消费单发）不丢脉冲
  uint32_t primask = BspEnterCritical();
  cmd.fire_single_pulse = sys->latched_single_fire;
  cmd.manual_unjam_pulse = sys->latched_manual_unjam;
  cmd.clear_fault_pulse = sys->latched_clear_fault;
  sys->input = cmd;
  BspExitCritical(primask);

  sys->prev_sw1 = rc_copy.rocker.sw1;
  sys->prev_sw2 = rc_copy.rocker.sw2;
  sys->prev_key_q = rc_copy.key.q;
  sys->prev_key_e = rc_copy.key.e;
  sys->prev_key_f = rc_copy.key.f;
  sys->prev_key_r = rc_copy.key.r;
  sys->prev_mouse_l = rc_copy.mouse.l;
}

void RobotCtrlStepManager(RobotSystem *sys, RefereeObject *referee,
                          uint32_t now_ms)
{
  (void)sys;
  if (referee != NULL)
  {
    RefereeUpdate(referee);
  }
  PeripheralManagerUpdateAll(now_ms);

  if (PeripheralManagerHasCriticalFault() ||
      !PeripheralManagerIsAllCriticalOnline())
  {
    PeripheralManagerEmergencyStopAll();
  }
  else
  {
    PeripheralManagerClearEmergencyStop();
  }
}

void RobotCtrlStepGimbal(RobotSystem *sys, float dt, uint32_t now_ms)
{
  if (sys == NULL || !sys->initialized || !isfinite(dt) || dt <= 0.0f)
  {
    return;
  }

  RobotInputCommand input = {0};
  RobotImuSnapshot imu = {0};
  bool clear_fault_req = false;

  uint32_t primask = BspEnterCritical();
  input = sys->input;
  imu = sys->imu;
  clear_fault_req = sys->latched_clear_fault;
  BspExitCritical(primask);

  float yaw_ratio = SafeRatio(sys->motor_map.gimbal_yaw.reduction_ratio);
  float pitch_ratio = SafeRatio(sys->motor_map.gimbal_pitch.reduction_ratio);
  float yaw_rel =
      (sys->yaw_motor.state.angle - sys->motor_map.gimbal_yaw.zero_angle) /
      yaw_ratio;
  float yaw_rel_omega = sys->yaw_motor.state.omega / yaw_ratio;
  float pitch_rel =
      (sys->pitch_motor.state.angle - sys->motor_map.gimbal_pitch.zero_angle) /
      pitch_ratio;
  float pitch_rel_omega = sys->pitch_motor.state.omega / pitch_ratio;

  bool yaw_rel_valid = sys->yaw_motor.state.angle_initialized &&
                       PeripheralIsReady(&sys->yaw_motor.guard);

  primask = BspEnterCritical();
  sys->yaw_rel_angle = yaw_rel;
  sys->yaw_rel_valid = yaw_rel_valid;
  BspExitCritical(primask);

  bool active = (input.master_mode != kRobotModeSafe) &&
                !PeripheralManagerIsEmergencyStopped();

  const AppGimbalControlConfig *gcfg = &sys->tuning.gimbal;
  bool use_imu = gcfg->use_imu_yaw_comp && imu.valid;
  float yaw_fb = use_imu ? (imu.chassis_yaw_continuous + yaw_rel) : yaw_rel;
  float yaw_omega_fb =
      use_imu ? (imu.chassis_yaw_rate + yaw_rel_omega) : yaw_rel_omega;

  if (!active)
  {
    ResetCascadePid(&sys->yaw_pos_pid, &sys->yaw_vel_pid);
    ResetCascadePid(&sys->pitch_pos_pid, &sys->pitch_vel_pid);
    GimbalFeedforwardReset(&sys->yaw_ff);
    GimbalFeedforwardReset(&sys->pitch_ff);
    sys->gimbal_active = false;
    sys->gimbal_targets_inited = false;
    sys->yaw_using_imu = use_imu;
    sys->yaw_torque_cmd = 0.0f;
    sys->pitch_torque_cmd = 0.0f;

    (void)ServiceDmMotor(sys, &sys->yaw_motor, &sys->yaw_tx,
                         (void *)sys->motor_map.gimbal_yaw.hfdcan, false,
                         clear_fault_req, 0.0f, now_ms);
    (void)ServiceDmMotor(sys, &sys->pitch_motor, &sys->pitch_tx,
                         (void *)sys->motor_map.gimbal_pitch.hfdcan, false,
                         clear_fault_req, 0.0f, now_ms);
    return;
  }

  // 进入使能或 IMU 可用性跳变时，无扰重锚定 Yaw 目标并清积分防阶跃
  if (!sys->gimbal_active || !sys->gimbal_targets_inited)
  {
    sys->yaw_target = yaw_fb;
    sys->pitch_target = pitch_rel;
    if (sys->gimbal_cfg.pitch_max > sys->gimbal_cfg.pitch_min)
    {
      sys->pitch_target = MathClamp(sys->pitch_target, sys->gimbal_cfg.pitch_min,
                                    sys->gimbal_cfg.pitch_max);
    }
    ResetCascadePid(&sys->yaw_pos_pid, &sys->yaw_vel_pid);
    ResetCascadePid(&sys->pitch_pos_pid, &sys->pitch_vel_pid);
    sys->gimbal_targets_inited = true;
    sys->yaw_using_imu = use_imu;
  }
  else if (sys->yaw_using_imu != use_imu)
  {
    sys->yaw_target = yaw_fb;
    ResetCascadePid(&sys->yaw_pos_pid, &sys->yaw_vel_pid);
    sys->yaw_using_imu = use_imu;
  }

  if (isfinite(input.yaw_delta))
  {
    sys->yaw_target += input.yaw_delta;
  }
  if (!use_imu && sys->gimbal_cfg.yaw_max > sys->gimbal_cfg.yaw_min)
  {
    sys->yaw_target = MathClamp(sys->yaw_target, sys->gimbal_cfg.yaw_min,
                                sys->gimbal_cfg.yaw_max);
  }
  if (isfinite(input.pitch_delta))
  {
    sys->pitch_target += input.pitch_delta;
  }
  if (sys->gimbal_cfg.pitch_max > sys->gimbal_cfg.pitch_min)
  {
    sys->pitch_target = MathClamp(sys->pitch_target, sys->gimbal_cfg.pitch_min,
                                  sys->gimbal_cfg.pitch_max);
  }

  float yaw_ref_omega = isfinite(input.yaw_delta) ? (input.yaw_delta / dt) : 0.0f;
  float pitch_ref_omega =
      isfinite(input.pitch_delta) ? (input.pitch_delta / dt) : 0.0f;

  GimbalFeedforwardOutput yaw_ff_out = GimbalFeedforwardCalculate(
      &sys->yaw_ff, yaw_ref_omega, 0.0f, yaw_rel, dt);
  GimbalFeedforwardOutput pitch_ff_out = GimbalFeedforwardCalculate(
      &sys->pitch_ff, pitch_ref_omega, 0.0f, pitch_rel, dt);

  float yaw_torque = 0.0f;
  if (PeripheralIsEnabled(&sys->yaw_motor.guard))
  {
    yaw_torque = ComputeCascadeTorque(
        &sys->yaw_pos_pid, &sys->yaw_vel_pid, sys->yaw_target, yaw_fb,
        yaw_omega_fb, yaw_ff_out.omega_ff, yaw_ff_out.output_ff,
        gcfg->yaw_torque_max);
  }
  else
  {
    ResetCascadePid(&sys->yaw_pos_pid, &sys->yaw_vel_pid);
    sys->yaw_target = yaw_fb;
  }

  float pitch_torque = 0.0f;
  if (PeripheralIsEnabled(&sys->pitch_motor.guard))
  {
    pitch_torque = ComputeCascadeTorque(
        &sys->pitch_pos_pid, &sys->pitch_vel_pid, sys->pitch_target, pitch_rel,
        pitch_rel_omega, pitch_ff_out.omega_ff, pitch_ff_out.output_ff,
        gcfg->pitch_torque_max);
  }
  else
  {
    ResetCascadePid(&sys->pitch_pos_pid, &sys->pitch_vel_pid);
    sys->pitch_target = MathClamp(pitch_rel, sys->gimbal_cfg.pitch_min,
                                  sys->gimbal_cfg.pitch_max);
  }

  sys->yaw_torque_cmd = yaw_torque;
  sys->pitch_torque_cmd = pitch_torque;
  sys->gimbal_active = true;

  (void)ServiceDmMotor(sys, &sys->yaw_motor, &sys->yaw_tx,
                       (void *)sys->motor_map.gimbal_yaw.hfdcan, true,
                       clear_fault_req, yaw_torque, now_ms);
  (void)ServiceDmMotor(sys, &sys->pitch_motor, &sys->pitch_tx,
                       (void *)sys->motor_map.gimbal_pitch.hfdcan, true,
                       clear_fault_req, pitch_torque, now_ms);
}

void RobotCtrlStepChassis(RobotSystem *sys, const RefereeObject *referee,
                          float dt, uint32_t now_ms)
{
  if (sys == NULL || !sys->initialized || !isfinite(dt) || dt <= 0.0f)
  {
    return;
  }

  RobotInputCommand input = {0};
  float yaw_rel = 0.0f;
  bool yaw_rel_valid = false;

  uint32_t primask = BspEnterCritical();
  input = sys->input;
  yaw_rel = sys->yaw_rel_angle;
  yaw_rel_valid = sys->yaw_rel_valid;
  BspExitCritical(primask);

  bool active = (input.master_mode != kRobotModeSafe) &&
                (input.chassis_mode != kRobotChassisDisabled) &&
                !PeripheralManagerIsEmergencyStopped();

  DjiMotor *group[kAppWheelCount] = {
      &sys->chassis_motors[kAppWheelLf],
      &sys->chassis_motors[kAppWheelLb],
      &sys->chassis_motors[kAppWheelRb],
      &sys->chassis_motors[kAppWheelRf],
  };
  uint8_t tx_data[8] = {0};

  if (!active)
  {
    for (uint8_t i = 0U; i < (uint8_t)kAppWheelCount; ++i)
    {
      DjiMotorDisable(&sys->chassis_motors[i]);
      sys->last_allocated_currents[i] = 0.0f;
    }
    PidReset(&sys->follow_pid);
    sys->ramp_vx.value = 0.0f;
    sys->ramp_vy.value = 0.0f;
    sys->ramp_omega.value = 0.0f;
    sys->chassis_active = false;
    DjiMotorPackCurrentGroup(group, kAppWheelCount,
                             sys->motor_map.chassis[0].tx_id, tx_data);
    (void)SendCanFrame(&sys->bus, (void *)sys->motor_map.chassis[0].hfdcan,
                       sys->motor_map.chassis[0].tx_id, tx_data);
    return;
  }

  const AppChassisControlConfig *ccfg = &sys->tuning.chassis;

  // 1. 就绪的 M3508 自动请求使能
  for (uint8_t i = 0U; i < (uint8_t)kAppWheelCount; ++i)
  {
    if (PeripheralIsReady(&sys->chassis_motors[i].guard) &&
        !PeripheralIsEnabled(&sys->chassis_motors[i].guard))
    {
      (void)DjiMotorEnable(&sys->chassis_motors[i]);
    }
  }

  // 2. 云台系期望速度旋转换算至底盘系
  float theta = yaw_rel_valid ? MathWrapPi(yaw_rel) : 0.0f;
  float cos_t = cosf(theta);
  float sin_t = sinf(theta);
  float vx_target = input.vx_gimbal * cos_t - input.vy_gimbal * sin_t;
  float vy_target = input.vx_gimbal * sin_t + input.vy_gimbal * cos_t;

  // 3. 底盘协调角速度目标
  float omega_target = 0.0f;
  if (input.chassis_mode == kRobotChassisFollow && yaw_rel_valid)
  {
    // yaw_rel = yaw_gimbal - yaw_chassis; 当 yaw_rel > 0 时底盘需逆时针(+omega)追随
    omega_target = PidCalculate(&sys->follow_pid, 0.0f, -theta);
  }
  else if (input.chassis_mode == kRobotChassisSpin)
  {
    omega_target = ccfg->spin_omega;
  }
  else
  {
    PidReset(&sys->follow_pid);
    omega_target = 0.0f;
  }

  float vx_cmd = MotionRampUpdate(&sys->ramp_vx, vx_target, ccfg->vx_rise_rate,
                                  ccfg->vx_fall_rate, dt);
  float vy_cmd = MotionRampUpdate(&sys->ramp_vy, vy_target, ccfg->vy_rise_rate,
                                  ccfg->vy_fall_rate, dt);
  float omega_cmd =
      MotionRampUpdate(&sys->ramp_omega, omega_target, ccfg->omega_rise_rate,
                       ccfg->omega_fall_rate, dt);

  vx_cmd = MathClamp(vx_cmd, -sys->chassis_cfg.max_speed,
                     sys->chassis_cfg.max_speed);
  vy_cmd = MathClamp(vy_cmd, -sys->chassis_cfg.max_speed,
                     sys->chassis_cfg.max_speed);
  omega_cmd = MathClamp(omega_cmd, -sys->chassis_cfg.max_omega,
                        sys->chassis_cfg.max_omega);

  // 4. 麦克纳姆轮逆运动学解算 + 转子速度限幅等比缩放
  ChassisSetVelocity(&sys->kinetics, vx_cmd, vy_cmd, omega_cmd);
  ChassisUpdateState(&sys->kinetics);

  float desired_rotor_omega[kAppWheelCount] = {0};
  float max_ratio = 1.0f;
  for (uint8_t i = 0U; i < (uint8_t)kAppWheelCount; ++i)
  {
    float red = SafeRatio(sys->motor_map.chassis[i].reduction_ratio);
    desired_rotor_omega[i] =
        (sys->kinetics.state.wheel_speed[i] / sys->chassis_cfg.wheel_radius) *
        red;
    if (ccfg->max_wheel_rotor_omega > 0.0f)
    {
      float r = fabsf(desired_rotor_omega[i]) / ccfg->max_wheel_rotor_omega;
      if (r > max_ratio)
      {
        max_ratio = r;
      }
    }
  }
  if (max_ratio > 1.0f)
  {
    float inv_scale = 1.0f / max_ratio;
    for (uint8_t i = 0U; i < (uint8_t)kAppWheelCount; ++i)
    {
      desired_rotor_omega[i] *= inv_scale;
    }
  }

  // 5. 执行 1 阶 LADRC 速度环并采集期望电流
  float desired_currents[kAppWheelCount] = {0};
  float measured_omegas[kAppWheelCount] = {0};
  PowerMotorModel models[kAppWheelCount];
  for (uint8_t i = 0U; i < (uint8_t)kAppWheelCount; ++i)
  {
    sys->chassis_motors[i].state.given_omega = desired_rotor_omega[i];
    DjiMotorCurrentCalculate(&sys->chassis_motors[i]);
    desired_currents[i] = sys->chassis_motors[i].state.given_current;
    measured_omegas[i] = sys->chassis_motors[i].state.omega;
    models[i] = ccfg->motor_power_model;
  }

  // 6. 裁判系统缓冲能量功率预算与等比例缩放分配（保留麦轮合外力方向）
  float ref_limit = ccfg->fallback_power_limit;
  float ref_buffer = ccfg->fallback_buffer_energy;
  if (referee != NULL && PeripheralIsOnline(&referee->guard) &&
      referee->game_robot_state.chassis_power_limit > 0U)
  {
    ref_limit = (float)referee->game_robot_state.chassis_power_limit;
    ref_buffer = (float)referee->power_heat_data.buffer_energy;
  }
  float budget = PowerBudgetUpdate(&sys->power_budget, ref_limit, ref_buffer,
                                   false, 0.0f, false, now_ms);
  sys->last_power_budget_w = budget;

  float allocated_currents[kAppWheelCount] = {0};
  if (budget > 0.0f)
  {
    (void)PowerAllocate(models, desired_currents, measured_omegas, NULL,
                        kAppWheelCount, budget, kPowerAllocProportional,
                        allocated_currents);
  }

  // 7. 回灌实际执行电流防 LESO 饱和并打包发送 0x200
  for (uint8_t i = 0U; i < (uint8_t)kAppWheelCount; ++i)
  {
    sys->chassis_motors[i].state.given_current = allocated_currents[i];
    sys->last_allocated_currents[i] = allocated_currents[i];
    DjiMotorTrackOutput(&sys->chassis_motors[i], allocated_currents[i]);
  }

  sys->chassis_active = true;
  DjiMotorPackCurrentGroup(group, kAppWheelCount,
                           sys->motor_map.chassis[0].tx_id, tx_data);
  (void)SendCanFrame(&sys->bus, (void *)sys->motor_map.chassis[0].hfdcan,
                     sys->motor_map.chassis[0].tx_id, tx_data);
}

static bool IsShooterHeatAllowed(const RobotSystem *sys,
                                 const RefereeObject *referee)
{
  const AppShootControlConfig *scfg = &sys->tuning.shoot;
  if (referee == NULL || !PeripheralIsOnline(&referee->guard) ||
      referee->game_robot_state.shooter_barrel_heat_limit == 0U)
  {
    return scfg->allow_fire_without_referee;
  }
  uint16_t limit = referee->game_robot_state.shooter_barrel_heat_limit;
  uint16_t heat = scfg->is_42mm_shooter
                      ? referee->power_heat_data.shooter_42mm_barrel_heat
                      : referee->power_heat_data.shooter_17mm_barrel_heat;
  return (uint32_t)heat + (uint32_t)scfg->heat_margin < (uint32_t)limit;
}

void RobotCtrlStepShoot(RobotSystem *sys, const RefereeObject *referee,
                        float dt, uint32_t now_ms)
{
  if (sys == NULL || !sys->initialized || !isfinite(dt) || dt <= 0.0f)
  {
    return;
  }

  RobotInputCommand input = {0};
  bool clear_fault_req = false;

  uint32_t primask = BspEnterCritical();
  input = sys->input;
  clear_fault_req = sys->latched_clear_fault;
  sys->latched_single_fire = false;
  sys->latched_manual_unjam = false;
  sys->latched_clear_fault = false;
  sys->input.fire_single_pulse = false;
  sys->input.manual_unjam_pulse = false;
  sys->input.clear_fault_pulse = false;
  BspExitCritical(primask);

  const AppShootControlConfig *scfg = &sys->tuning.shoot;
  bool active = (input.master_mode != kRobotModeSafe) &&
                !PeripheralManagerIsEmergencyStopped();

  DjiMotor *fric_group[kAppFrictionCount] = {
      &sys->friction_motors[kAppFrictionLeft],
      &sys->friction_motors[kAppFrictionRight],
  };
  uint8_t fric_tx[8] = {0};

  // 1. 摩擦轮双机联锁与无减速箱 M3508 LADRC 闭环
  bool fric_healthy =
      PeripheralIsReady(&sys->friction_motors[kAppFrictionLeft].guard) &&
      PeripheralIsReady(&sys->friction_motors[kAppFrictionRight].guard);

  bool fric_cmd_on = active && input.friction_enabled && fric_healthy;
  float fric_target_omega = 0.0f;

  if (!active || !fric_healthy)
  {
    DjiMotorDisable(&sys->friction_motors[kAppFrictionLeft]);
    DjiMotorDisable(&sys->friction_motors[kAppFrictionRight]);
    sys->friction_ramp.value = 0.0f;
    sys->friction_ready = false;
  }
  else
  {
    float target = fric_cmd_on ? sys->shoot_cfg.friction_omega : 0.0f;
    fric_target_omega = MotionRampUpdate(
        &sys->friction_ramp, target, scfg->friction_ramp_rise_rate,
        scfg->friction_ramp_fall_rate, dt);

    if (fric_cmd_on || fabsf(fric_target_omega) > 5.0f)
    {
      for (uint8_t i = 0U; i < (uint8_t)kAppFrictionCount; ++i)
      {
        if (PeripheralIsReady(&sys->friction_motors[i].guard) &&
            !PeripheralIsEnabled(&sys->friction_motors[i].guard))
        {
          (void)DjiMotorEnable(&sys->friction_motors[i]);
        }
        float red = SafeRatio(sys->motor_map.shoot_friction[i].reduction_ratio);
        sys->friction_motors[i].state.given_omega = fric_target_omega * red;
        DjiMotorCurrentCalculate(&sys->friction_motors[i]);
      }
    }
    else
    {
      DjiMotorDisable(&sys->friction_motors[kAppFrictionLeft]);
      DjiMotorDisable(&sys->friction_motors[kAppFrictionRight]);
      sys->friction_ramp.value = 0.0f;
    }

    float left_omega = sys->friction_motors[kAppFrictionLeft].state.omega /
                       SafeRatio(sys->motor_map.shoot_friction[kAppFrictionLeft]
                                     .reduction_ratio);
    float right_omega =
        sys->friction_motors[kAppFrictionRight].state.omega /
        SafeRatio(
            sys->motor_map.shoot_friction[kAppFrictionRight].reduction_ratio);

    sys->friction_ready =
        fric_cmd_on &&
        (left_omega >= scfg->friction_min_fire_omega) &&
        (right_omega >= scfg->friction_min_fire_omega) &&
        (fabsf(left_omega - sys->shoot_cfg.friction_omega) <=
         scfg->friction_ready_tolerance) &&
        (fabsf(right_omega - sys->shoot_cfg.friction_omega) <=
         scfg->friction_ready_tolerance);
  }

  DjiMotorPackCurrentGroup(fric_group, kAppFrictionCount,
                           sys->motor_map.shoot_friction[0].tx_id, fric_tx);
  (void)SendCanFrame(&sys->bus, (void *)sys->motor_map.shoot_friction[0].hfdcan,
                     sys->motor_map.shoot_friction[0].tx_id, fric_tx);

  // 2. 拨弹盘 DM4310 位置/速度串级控制、热量拦截与卡弹退弹
  float dial_ratio = SafeRatio(sys->motor_map.shoot_dial.reduction_ratio);
  float dial_angle =
      (sys->dial_motor.state.angle - sys->motor_map.shoot_dial.zero_angle) /
      dial_ratio;
  float dial_omega = sys->dial_motor.state.omega / dial_ratio;

  if (!active)
  {
    ResetCascadePid(&sys->dial_pos_pid, &sys->dial_vel_pid);
    sys->dial_target_inited = false;
    sys->dial_state = kRobotDialIdle;
    sys->jam_timer_active = false;
    sys->dial_torque_cmd = 0.0f;
    sys->shoot_active = false;

    (void)ServiceDmMotor(sys, &sys->dial_motor, &sys->dial_tx,
                         (void *)sys->motor_map.shoot_dial.hfdcan, false,
                         clear_fault_req, 0.0f, now_ms);
    return;
  }

  float dial_torque = 0.0f;
  if (PeripheralIsEnabled(&sys->dial_motor.guard))
  {
    if (!sys->shoot_active || !sys->dial_target_inited)
    {
      sys->dial_target_angle = dial_angle;
      sys->dial_target_inited = true;
      sys->dial_state = kRobotDialIdle;
      sys->jam_timer_active = false;
      ResetCascadePid(&sys->dial_pos_pid, &sys->dial_vel_pid);
    }

    bool heat_ok = IsShooterHeatAllowed(sys, referee);
    float feed_step = fabsf(sys->shoot_cfg.feed_angle);
    uint32_t burst_period_ms =
        (sys->shoot_cfg.max_frequency > 0.0f)
            ? (uint32_t)(1000.0f / sys->shoot_cfg.max_frequency)
            : 100U;
    if (burst_period_ms == 0U)
    {
      burst_period_ms = 1U;
    }

    if (sys->dial_state == kRobotDialUnjamming)
    {
      if ((uint32_t)(now_ms - sys->unjam_start_ms) >= scfg->unjam_duration_ms)
      {
        sys->dial_state = kRobotDialIdle;
        sys->dial_target_angle = dial_angle;
        sys->jam_timer_active = false;
      }
    }
    else
    {
      if (input.manual_unjam_pulse)
      {
        sys->dial_state = kRobotDialUnjamming;
        sys->unjam_start_ms = now_ms;
        sys->dial_target_angle = dial_angle - scfg->unjam_reverse_angle;
        sys->jam_timer_active = false;
      }
      else
      {
        if (sys->friction_ready && heat_ok && feed_step > 0.0f)
        {
          if (input.fire_single_pulse)
          {
            sys->dial_target_angle += feed_step;
            sys->last_burst_shot_ms = now_ms;
          }
          else if (input.fire_burst_hold &&
                   (uint32_t)(now_ms - sys->last_burst_shot_ms) >=
                       burst_period_ms &&
                   fabsf(sys->dial_target_angle - dial_angle) <
                       0.5f * feed_step)
          {
            sys->dial_target_angle += feed_step;
            sys->last_burst_shot_ms = now_ms;
          }
        }

        // 卡弹检测：位置偏差大 + 转速停滞 + 出力高，持续超时则反转退弹
        bool jam_cond =
            (fabsf(sys->dial_target_angle - dial_angle) >
             scfg->jam_angle_err_rad) &&
            (fabsf(dial_omega) < scfg->jam_omega_thresh) &&
            (fabsf(sys->dial_torque_cmd) >= scfg->jam_torque_thresh);

        if (jam_cond)
        {
          if (!sys->jam_timer_active)
          {
            sys->jam_timer_active = true;
            sys->jam_start_ms = now_ms;
          }
          else if ((uint32_t)(now_ms - sys->jam_start_ms) >= scfg->jam_detect_ms)
          {
            sys->dial_state = kRobotDialUnjamming;
            sys->unjam_start_ms = now_ms;
            sys->dial_target_angle = dial_angle - scfg->unjam_reverse_angle;
            sys->jam_timer_active = false;
          }
        }
        else
        {
          sys->jam_timer_active = false;
        }
      }
    }

    dial_torque = ComputeCascadeTorque(
        &sys->dial_pos_pid, &sys->dial_vel_pid, sys->dial_target_angle,
        dial_angle, dial_omega, 0.0f, 0.0f, scfg->dial_torque_max);
  }
  else
  {
    ResetCascadePid(&sys->dial_pos_pid, &sys->dial_vel_pid);
    sys->dial_target_inited = false;
    sys->jam_timer_active = false;
  }

  sys->dial_torque_cmd = dial_torque;
  sys->shoot_active = true;

  (void)ServiceDmMotor(sys, &sys->dial_motor, &sys->dial_tx,
                       (void *)sys->motor_map.shoot_dial.hfdcan, true,
                       clear_fault_req, dial_torque, now_ms);
}
