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

static bool StateIsReady(PeripheralState state)
{
  return (state == kPeripheralStateDisabled) ||
         (state == kPeripheralStateEnabled);
}

static bool StateIsEnabled(PeripheralState state)
{
  return state == kPeripheralStateEnabled;
}

static bool HasYawSoftLimit(const RobotSystem *sys)
{
  return (sys != NULL) && isfinite(sys->gimbal_cfg.yaw_min) &&
         isfinite(sys->gimbal_cfg.yaw_max) &&
         (sys->gimbal_cfg.yaw_max > sys->gimbal_cfg.yaw_min);
}

static bool IsSpinAllowed(const RobotSystem *sys)
{
  return (sys != NULL) && sys->tuning.input.enable_spin &&
         !HasYawSoftLimit(sys);
}

static float ClampYawTargetToLimit(const RobotSystem *sys, bool use_imu,
                                   float chassis_yaw, float target)
{
  if (!HasYawSoftLimit(sys))
  {
    return target;
  }
  if (use_imu)
  {
    float base = isfinite(chassis_yaw) ? chassis_yaw : 0.0f;
    return MathClamp(target, base + sys->gimbal_cfg.yaw_min,
                     base + sys->gimbal_cfg.yaw_max);
  }
  return MathClamp(target, sys->gimbal_cfg.yaw_min, sys->gimbal_cfg.yaw_max);
}

static float ComputeThermalDerateScale(float temp_c, float warn_c, float max_c)
{
  if (!isfinite(temp_c) || !isfinite(warn_c) || !isfinite(max_c) ||
      max_c <= warn_c || warn_c <= 0.0f)
  {
    return 1.0f;
  }
  if (temp_c <= warn_c)
  {
    return 1.0f;
  }
  if (temp_c >= max_c)
  {
    return 0.0f;
  }
  return (max_c - temp_c) / (max_c - warn_c);
}

static bool ReadDt7Snapshot(const Dt7Object *dt7, Dt7Snapshot *out)
{
  if (out == NULL)
  {
    return false;
  }
  memset(out, 0, sizeof(*out));
  if (dt7 == NULL)
  {
    return false;
  }
  if (dt7 == &g_dt7_object)
  {
    return Dt7GetSnapshot(out);
  }
  uint32_t primask = BspEnterCritical();
  out->rocker = dt7->rocker;
  out->mouse = dt7->mouse;
  out->key = dt7->key;
  out->frame_count = dt7->frame_count;
  out->last_update_tick = dt7->last_update_tick;
  out->guard_state = dt7->guard.state;
  BspExitCritical(primask);
  return true;
}

static Quaternion ComputeBarrelWorldQuat(Quaternion q_wc, float yaw_rel,
                                           float pitch_rel)
{
  Quaternion q_yaw = {
      .w = cosf(0.5f * yaw_rel),
      .x = 0.0f,
      .y = 0.0f,
      .z = sinf(0.5f * yaw_rel),
  };
  // FLU 右手系绕 +Y 正转会使枪口俯低，故枪口仰起 +pitch_rel 对应绕 +Y 旋转 -pitch_rel
  Quaternion q_pitch = {
      .w = cosf(-0.5f * pitch_rel),
      .x = 0.0f,
      .y = sinf(-0.5f * pitch_rel),
      .z = 0.0f,
  };
  return QuaternionNormalize(
      QuaternionMultiply(QuaternionMultiply(q_wc, q_yaw), q_pitch));
}

static void ExtractBarrelGravityFrame(Quaternion q_wg, float *pitch_world_out,
                                      float *z_x_out, float *z_z_out)
{
  float z_x = 2.0f * (q_wg.x * q_wg.z - q_wg.w * q_wg.y);
  float z_z = 1.0f - 2.0f * (q_wg.x * q_wg.x + q_wg.y * q_wg.y);
  if (z_x_out != NULL)
  {
    *z_x_out = z_x;
  }
  if (z_z_out != NULL)
  {
    *z_z_out = z_z;
  }
  if (pitch_world_out != NULL)
  {
    *pitch_world_out = asinf(MathClamp(z_x, -1.0f, 1.0f));
  }
}

static void ClampVectorRadial(float *x, float *y, float max_mag)
{
  if (!isfinite(max_mag) || max_mag <= 0.0f)
  {
    *x = 0.0f;
    *y = 0.0f;
    return;
  }
  float mag = sqrtf((*x) * (*x) + (*y) * (*y));
  if (mag > max_mag && mag > 1.0e-6f)
  {
    float scale = max_mag / mag;
    *x *= scale;
    *y *= scale;
  }
}

static void UpdateGimbalFrameVelocityRamp(float *cur_x, float *cur_y,
                                          float target_x, float target_y,
                                          float max_speed, float rise_x,
                                          float fall_x, float rise_y,
                                          float fall_y, float dt)
{
  if (!isfinite(target_x))
  {
    target_x = 0.0f;
  }
  if (!isfinite(target_y))
  {
    target_y = 0.0f;
  }
  ClampVectorRadial(&target_x, &target_y, max_speed);

  float dx = target_x - *cur_x;
  float dy = target_y - *cur_y;
  float dist = sqrtf(dx * dx + dy * dy);
  if (dist > 1.0e-6f)
  {
    bool braking = ((*cur_x) * dx + (*cur_y) * dy) < 0.0f;
    float rx = braking ? fall_x : rise_x;
    float ry = braking ? fall_y : rise_y;
    if (isfinite(rx) && isfinite(ry) && rx > 0.0f && ry > 0.0f)
    {
      float ux = dx / dist;
      float uy = dy / dist;
      float inv_rx = ux / rx;
      float inv_ry = uy / ry;
      float denom = sqrtf(inv_rx * inv_rx + inv_ry * inv_ry);
      float a_max = (denom > 1.0e-6f) ? (1.0f / denom) : 0.0f;
      float max_step = a_max * dt;
      if (max_step < dist)
      {
        *cur_x += ux * max_step;
        *cur_y += uy * max_step;
      }
      else
      {
        *cur_x = target_x;
        *cur_y = target_y;
      }
    }
    else
    {
      *cur_x = target_x;
      *cur_y = target_y;
    }
  }
  ClampVectorRadial(cur_x, cur_y, max_speed);
}

static void ReadRefereePowerPorts(const RefereeObject *referee,
                                  bool *chassis_on, bool *gimbal_on,
                                  bool *shoot_on)
{
  bool c_on = true;
  bool g_on = true;
  bool s_on = true;

  if (referee != NULL && PeripheralIsOnline(&referee->guard))
  {
    RefereeGameRobotState rstate = {0};
    // 仅当收到真实 0x0201 帧（robot_id != 0）时启用供电门控，兼容无 robot_id 的台架测试
    if (RefereeGetRobotState(referee, &rstate) && rstate.robot_id != 0U)
    {
      c_on = (rstate.power_management_chassis_output != 0U);
      g_on = (rstate.power_management_gimbal_output != 0U);
      s_on = (rstate.power_management_shooter_output != 0U);
    }
  }

  if (chassis_on != NULL)
  {
    *chassis_on = c_on;
  }
  if (gimbal_on != NULL)
  {
    *gimbal_on = g_on;
  }
  if (shoot_on != NULL)
  {
    *shoot_on = s_on;
  }
}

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

static void ResetTdNlState(TdNlObject *td, float pos)
{
  if (td == NULL)
  {
    return;
  }
  td->x1 = isfinite(pos) ? pos : 0.0f;
  td->x2 = 0.0f;
  td->fh = 0.0f;
}

static bool HasPitchGravityCompConfig(const GravityCompConfig *cfg)
{
  return (cfg != NULL) &&
         (cfg->enable_gravity || (cfg->spring_mode != kSpringCompNone) ||
          (cfg->custom_spring_fn != NULL));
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

static float ComputeCascadeLadrcTorque(PidObject *pos_pid,
                                       LadrcObject *vel_ladrc,
                                       float pos_target, float pos_feedback,
                                       float vel_feedback, float omega_ff,
                                       float accel_ff_rad_s2, float dist_ff_nm,
                                       float torque_max)
{
  float vel_target = PidCalculate(pos_pid, pos_target, pos_feedback);
  if (isfinite(omega_ff))
  {
    vel_target += omega_ff;
  }
  if (pos_pid->output_max > 0.0f)
  {
    vel_target =
        MathClamp(vel_target, -pos_pid->output_max, pos_pid->output_max);
  }
  float ref_dot = isfinite(accel_ff_rad_s2) ? accel_ff_rad_s2 : 0.0f;
  float dist_ff = isfinite(dist_ff_nm) ? dist_ff_nm : 0.0f;
  float raw_torque = LadrcCalculateFull(vel_ladrc, vel_target, ref_dot, 0.0f,
                                        dist_ff, vel_feedback);
  float limit = (isfinite(torque_max) && torque_max > 0.0f) ? torque_max : 0.0f;
  float clamped = MathClamp(raw_torque, -limit, limit);
  if (clamped != raw_torque)
  {
    LadrcTrackTotalOutput(vel_ladrc, clamped);
  }
  return clamped;
}

static bool InitGimbalAxisLadrc(LadrcObject *ladrc,
                                const DjiMotorLadrcConfig *cfg,
                                float default_w0, float default_wc,
                                float default_b0, float torque_max)
{
  float w0 = (cfg != NULL && isfinite(cfg->omega_0) && cfg->omega_0 > 0.0f)
                 ? cfg->omega_0
                 : default_w0;
  float wc = (cfg != NULL && isfinite(cfg->omega_c) && cfg->omega_c > 0.0f)
                 ? cfg->omega_c
                 : default_wc;
  float b0 = (cfg != NULL && isfinite(cfg->b0) && cfg->b0 > 0.0f) ? cfg->b0
                                                                   : default_b0;
  float period_s =
      (cfg != NULL && cfg->period_ms > 0U) ? ((float)cfg->period_ms * 0.001f)
                                           : 0.001f;
  float limit = (isfinite(torque_max) && torque_max > 0.0f) ? torque_max : 6.0f;

  LadrcConfig lcfg;
  LadrcConfigInit(&lcfg, kLadrcOrder1st, w0, wc, b0, period_s, limit);
  if (!LadrcInit(ladrc, &lcfg))
  {
    return false;
  }
  (void)AppTaskBindPeriod(kAppTaskGimbal, LadrcPeriodCallback, ladrc);
  return true;
}

/**
 * @brief 统一管理单台 DM4310 电机上电探测、清错、失能置零、使能与 MIT 力矩/本地阻尼下发
 * @return true 当前处于闭环使能且已发送有效力矩帧
 */
static bool ServiceDmMotor(RobotSystem *sys, DmMotor *motor,
                           RobotDmTxTracker *tracker, void *can_bus,
                           bool active, bool clear_fault_req,
                           bool save_hw_zero_req, float mit_kd,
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
    tracker->has_enable_tx = false;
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
    tracker->has_enable_tx = false;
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

  // 3. 安全失能或全局急停态：按请求执行失能态 0xFE 硬件置零，否则发送 0xFD 保活
  if (!active || PeripheralManagerIsEmergencyStopped())
  {
    if (save_hw_zero_req && state == kPeripheralStateDisabled &&
        !tracker->was_enabled)
    {
      DmMotorPackZeroOffset(motor, tx_data);
      (void)SendCanFrame(&sys->bus, can_bus, tx_id, tx_data);
      tracker->has_enable_tx = false;
      return false;
    }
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
    tracker->has_enable_tx = false;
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

  // 5. 闭环使能态：以 MIT 力矩模式（kp=0, 可选本地 kd 阻尼）发送计算力矩
  if (state == kPeripheralStateEnabled)
  {
    motor->state.kp = 0.0f;
    motor->state.kd = (isfinite(mit_kd) && mit_kd > 0.0f)
                          ? MathClamp(mit_kd, 0.0f, 5.0f)
                          : 0.0f;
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
  sys->default_chassis_cfg = *chassis_cfg;
  sys->gimbal_cfg = *gimbal_cfg;
  sys->shoot_cfg = *shoot_cfg;
  sys->motor_map = *motor_map;
  sys->tuning = *tuning;
  sys->bus = *bus;

  sys->prev_sw1 = kRcSwDown;
  sys->prev_sw2 = kRcSwDown;
  sys->kb_chassis_mode = kRobotChassisFollow;
  sys->imu.chassis_quat = (Quaternion){.w = 1.0f, .x = 0.0f, .y = 0.0f, .z = 0.0f};
  sys->chassis_power_on = true;
  sys->gimbal_power_on = true;
  sys->shoot_power_on = true;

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
  TdNlInit(&sys->yaw_td, sys->tuning.gimbal.yaw_td_r,
           sys->tuning.gimbal.yaw_td_h);
  TdNlInit(&sys->pitch_td, sys->tuning.gimbal.pitch_td_r,
           sys->tuning.gimbal.pitch_td_h);

  if (!InitGimbalAxisLadrc(&sys->yaw_vel_ladrc,
                           &sys->tuning.gimbal.yaw_vel_ladrc, 60.0f, 15.0f,
                           25.0f, sys->tuning.gimbal.yaw_torque_max) ||
      !InitGimbalAxisLadrc(&sys->pitch_vel_ladrc,
                           &sys->tuning.gimbal.pitch_vel_ladrc, 60.0f, 14.0f,
                           25.0f, sys->tuning.gimbal.pitch_torque_max))
  {
    return false;
  }

  sys->barrel_world_quat =
      (Quaternion){.w = 1.0f, .x = 0.0f, .y = 0.0f, .z = 0.0f};
  float def_speed = sys->tuning.vision.default_bullet_speed;
  sys->cached_bullet_speed =
      (isfinite(def_speed) && def_speed > 8.0f && def_speed < 40.0f)
          ? def_speed
          : 15.5f;
  MotionTrajectoryReset(&sys->dial_traj, 0.0f,
                        sys->tuning.shoot.dial_shot_duration_s);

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
    sys->imu.chassis_quat =
        (Quaternion){.w = 1.0f, .x = 0.0f, .y = 0.0f, .z = 0.0f};
    sys->imu.chassis_yaw_rate = 0.0f;
    sys->imu_yaw_inited = false;
    BspExitCritical(primask);
    return;
  }

  float raw_yaw = imu->euler.yaw;
  float roll = isfinite(imu->euler.roll) ? imu->euler.roll : 0.0f;
  float pitch = isfinite(imu->euler.pitch) ? imu->euler.pitch : 0.0f;

  Quaternion q = Bmi088ImuGetQuaternion(imu);
  bool q_valid = isfinite(q.w) && isfinite(q.x) && isfinite(q.y) &&
                 isfinite(q.z) &&
                 ((q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z) >= 1.0e-6f);
  if (q_valid)
  {
    q = QuaternionNormalize(q);
  }
  else
  {
    Euler e = {.roll = roll, .pitch = pitch, .yaw = raw_yaw};
    q = QuaternionNormalize(EulerToQuaternion(e));
  }

  float yaw_rate = 0.0f;
  if (imu->imu_eskf.is_inited != 0U && isfinite(imu->euler_rate.yaw_rate))
  {
    yaw_rate = imu->euler_rate.yaw_rate;
  }
  else if (isfinite(imu->euler_rate.yaw_rate) &&
           fabsf(imu->euler_rate.yaw_rate) > 1.0e-7f)
  {
    yaw_rate = imu->euler_rate.yaw_rate;
  }
  else
  {
    float q_body = (isfinite(imu->corrected_gyro[1]) &&
                    isfinite(imu->gyro_bias[1]))
                       ? (imu->corrected_gyro[1] - imu->gyro_bias[1])
                       : 0.0f;
    float r_body = imu->corrected_gyro[2] - imu->gyro_bias[2];
    float cos_p = cosf(pitch);
    if (fabsf(cos_p) < 1.0e-4f)
    {
      cos_p = copysignf(1.0e-4f, cos_p);
    }
    yaw_rate = (q_body * sinf(roll) + r_body * cosf(roll)) / cos_p;
  }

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
  sys->imu.chassis_quat = q;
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

  Dt7Snapshot rc_snap = {0};
  bool has_dt7 = ReadDt7Snapshot(dt7, &rc_snap);
  bool has_new_rc_frame = !sys->has_dt7_frame_count ||
                          (rc_snap.frame_count != sys->prev_dt7_frame_count);
  sys->prev_dt7_frame_count = rc_snap.frame_count;
  sys->has_dt7_frame_count = true;

  const AppInputConfig *icfg = &sys->tuning.input;
  RobotInputCommand cmd = {0};
  bool clear_fault_edge = false;

  bool rc_safe = !has_dt7 || !StateIsReady(rc_snap.guard_state) ||
                 SwitchIsDown(rc_snap.rocker.sw2) ||
                 PeripheralManagerIsEmergencyStopped();

  if (rc_safe)
  {
    cmd.master_mode = kRobotModeSafe;
    cmd.chassis_mode = kRobotChassisDisabled;
    sys->fire_armed = false;
    sys->fire_hold_timing = false;
    sys->kb_friction_on = false;
    sys->prev_wheel_clear_active = false;
    sys->latched_single_fire = false;
    sys->latched_manual_unjam = false;

    uint32_t primask = BspEnterCritical();
    sys->input = cmd;
    BspExitCritical(primask);

    sys->prev_sw1 = rc_snap.rocker.sw1;
    sys->prev_sw2 = rc_snap.rocker.sw2;
    sys->prev_key_q = rc_snap.key.q;
    sys->prev_key_e = rc_snap.key.e;
    sys->prev_key_f = rc_snap.key.f;
    sys->prev_key_r = rc_snap.key.r;
    sys->prev_mouse_l = rc_snap.mouse.l;
    return;
  }

  bool dt7_rc_mode = SwitchIsMid(rc_snap.rocker.sw2) ||
                     (!icfg->enable_keymouse && SwitchIsUp(rc_snap.rocker.sw2));
  if (dt7_rc_mode)
  {
    // 遥控器模式（SW2 中位；关闭键鼠时 SW2 上位作为 DT7 云台底盘分离模式）
    cmd.master_mode = kRobotModeRc;
    bool prev_was_dt7_rc =
        (sys->prev_sw2 == kRcSwMid) ||
        (!icfg->enable_keymouse && sys->prev_sw2 == kRcSwUp);
    if (!prev_was_dt7_rc)
    {
      // 刚进入遥控器模式时，若 SW1 已在上位则锁定发射，防止切档误发
      sys->fire_armed = !SwitchIsUp(rc_snap.rocker.sw1);
      sys->fire_hold_timing = false;
      sys->prev_wheel_clear_active = false;
    }

    float nx = NormalizeStick(rc_snap.rocker.ch3, icfg->stick_deadband,
                              icfg->stick_full_scale);
    float ny = -NormalizeStick(rc_snap.rocker.ch2, icfg->stick_deadband,
                               icfg->stick_full_scale);
    float stick_norm = sqrtf(nx * nx + ny * ny);
    if (stick_norm > 1.0f)
    {
      nx /= stick_norm;
      ny /= stick_norm;
    }
    float nyaw = -NormalizeStick(rc_snap.rocker.ch0, icfg->stick_deadband,
                                 icfg->stick_full_scale);
    float npitch = NormalizeStick(rc_snap.rocker.ch1, icfg->stick_deadband,
                                  icfg->stick_full_scale);

    cmd.vx_gimbal = nx * sys->chassis_cfg.max_speed;
    cmd.vy_gimbal = ny * sys->chassis_cfg.max_speed;
    cmd.yaw_delta = nyaw * icfg->rc_yaw_rate_max * dt;
    cmd.pitch_delta = npitch * icfg->rc_pitch_rate_max * dt;

    // 关闭键鼠时 SW2 上位进入云台底盘分离；中位按拨轮触发小陀螺（受 enable_spin 与 Yaw 软限位保护）
    if (SwitchIsUp(rc_snap.rocker.sw2))
    {
      cmd.chassis_mode = kRobotChassisSeparate;
    }
    else if (IsSpinAllowed(sys) &&
             (rc_snap.rocker.wheel > icfg->wheel_spin_threshold))
    {
      cmd.chassis_mode = kRobotChassisSpin;
    }
    else
    {
      cmd.chassis_mode = kRobotChassisFollow;
    }

    if (SwitchIsDown(rc_snap.rocker.sw1))
    {
      cmd.friction_enabled = false;
      sys->fire_armed = true;
      sys->fire_hold_timing = false;
    }
    else if (SwitchIsMid(rc_snap.rocker.sw1))
    {
      cmd.friction_enabled = true;
      sys->fire_armed = true;
      sys->fire_hold_timing = false;
    }
    else if (SwitchIsUp(rc_snap.rocker.sw1))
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

    bool wheel_clear_active =
        (rc_snap.rocker.wheel < -icfg->wheel_spin_threshold) &&
        SwitchIsDown(rc_snap.rocker.sw1);
    if (wheel_clear_active && !sys->prev_wheel_clear_active)
    {
      // 下位时拨轮向下边沿：单次递增清错序号，广播给云台与发射双消费者
      clear_fault_edge = true;
    }
    sys->prev_wheel_clear_active = wheel_clear_active;
  }
  else
  {
    // 键鼠模式（SW2 上位）
    cmd.master_mode = kRobotModeKeyMouse;
    sys->prev_wheel_clear_active = false;
    if (sys->prev_sw2 != kRcSwUp)
    {
      sys->fire_armed = (rc_snap.mouse.l == 0U);
      sys->fire_hold_timing = false;
      if (sys->kb_chassis_mode == kRobotChassisDisabled)
      {
        sys->kb_chassis_mode = kRobotChassisFollow;
      }
    }

    // Q: 跟随 <-> 小陀螺（受 enable_spin 与 Yaw 软限位保护）; E: 跟随 <-> 分离
    if (rc_snap.key.q != 0U && sys->prev_key_q == 0U)
    {
      if (IsSpinAllowed(sys))
      {
        sys->kb_chassis_mode = (sys->kb_chassis_mode == kRobotChassisSpin)
                                   ? kRobotChassisFollow
                                   : kRobotChassisSpin;
      }
      else
      {
        sys->kb_chassis_mode = kRobotChassisFollow;
      }
    }
    if (!IsSpinAllowed(sys) && sys->kb_chassis_mode == kRobotChassisSpin)
    {
      sys->kb_chassis_mode = kRobotChassisFollow;
    }
    if (rc_snap.key.e != 0U && sys->prev_key_e == 0U)
    {
      sys->kb_chassis_mode = (sys->kb_chassis_mode == kRobotChassisSeparate)
                                 ? kRobotChassisFollow
                                 : kRobotChassisSeparate;
    }
    if (rc_snap.key.f != 0U && sys->prev_key_f == 0U)
    {
      sys->kb_friction_on = !sys->kb_friction_on;
    }
    if (rc_snap.key.r != 0U && sys->prev_key_r == 0U)
    {
      sys->latched_manual_unjam = true;
      clear_fault_edge = true;
    }

    float speed_scale = icfg->kb_normal_speed_scale;
    if (rc_snap.key.shift != 0U)
    {
      speed_scale = icfg->kb_boost_speed_scale;
    }
    else if (rc_snap.key.ctrl != 0U)
    {
      speed_scale = icfg->kb_slow_speed_scale;
    }

    float move_x = (float)((int16_t)rc_snap.key.w - (int16_t)rc_snap.key.s);
    float move_y = (float)((int16_t)rc_snap.key.a - (int16_t)rc_snap.key.d);
    float norm = sqrtf(move_x * move_x + move_y * move_y);
    if (norm > 1.0f)
    {
      move_x /= norm;
      move_y /= norm;
    }

    cmd.chassis_mode = sys->kb_chassis_mode;
    cmd.vx_gimbal = move_x * sys->chassis_cfg.max_speed * speed_scale;
    cmd.vy_gimbal = move_y * sys->chassis_cfg.max_speed * speed_scale;

    if (has_new_rc_frame)
    {
      float aim_scale =
          (rc_snap.mouse.r != 0U) ? icfg->mouse_precision_scale : 1.0f;
      cmd.yaw_delta =
          -(float)rc_snap.mouse.x * icfg->mouse_yaw_sens * aim_scale;
      cmd.pitch_delta = (float)rc_snap.mouse.y * icfg->mouse_pitch_sens *
                        icfg->mouse_pitch_dir * aim_scale;
    }
    else
    {
      cmd.yaw_delta = 0.0f;
      cmd.pitch_delta = 0.0f;
    }
    cmd.vision_aim_req = (rc_snap.mouse.r != 0U) && sys->tuning.vision.enabled;
    cmd.vision_mode_req = cmd.vision_aim_req ? 1U : 0U;

    cmd.friction_enabled = sys->kb_friction_on;
    if (rc_snap.mouse.l == 0U)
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
  if (clear_fault_edge)
  {
    sys->clear_fault_seq++;
  }
  cmd.fire_single_pulse = sys->latched_single_fire;
  cmd.manual_unjam_pulse = sys->latched_manual_unjam;
  cmd.clear_fault_pulse = clear_fault_edge;
  sys->input = cmd;
  BspExitCritical(primask);

  sys->prev_sw1 = rc_snap.rocker.sw1;
  sys->prev_sw2 = rc_snap.rocker.sw2;
  sys->prev_key_q = rc_snap.key.q;
  sys->prev_key_e = rc_snap.key.e;
  sys->prev_key_f = rc_snap.key.f;
  sys->prev_key_r = rc_snap.key.r;
  sys->prev_mouse_l = rc_snap.mouse.l;
}

void RobotCtrlStepManager(RobotSystem *sys, RefereeObject *referee,
                          uint32_t now_ms)
{
  if (referee != NULL)
  {
    RefereeUpdate(referee);
  }
  PeripheralManagerUpdateAll(now_ms);

  if (sys != NULL && sys->initialized)
  {
    bool c_on = true;
    bool g_on = true;
    bool s_on = true;
    ReadRefereePowerPorts(referee, &c_on, &g_on, &s_on);
    uint32_t primask = BspEnterCritical();
    sys->chassis_power_on = c_on;
    sys->gimbal_power_on = g_on;
    sys->shoot_power_on = s_on;
    BspExitCritical(primask);
  }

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

void RobotCtrlUpdateVisionCommand(RobotSystem *sys,
                                  const RobotVisionCommand *cmd)
{
  if (sys == NULL || !sys->initialized)
  {
    return;
  }

  RobotVisionCommand safe = {0};
  if (cmd != NULL && cmd->valid && cmd->mode <= 2U &&
      isfinite(cmd->yaw) && isfinite(cmd->yaw_velocity) &&
      isfinite(cmd->yaw_acceleration) && isfinite(cmd->pitch) &&
      isfinite(cmd->pitch_velocity) && isfinite(cmd->pitch_acceleration))
  {
    safe = *cmd;
  }

  uint32_t primask = BspEnterCritical();
  sys->vision_cmd = safe;
  BspExitCritical(primask);
}

bool RobotCtrlBuildVisionState(RobotSystem *sys, const RefereeObject *referee,
                               RobotVisionUplinkState *out)
{
  if (sys == NULL || !sys->initialized || out == NULL)
  {
    return false;
  }

  Quaternion q_wg = {.w = 1.0f, .x = 0.0f, .y = 0.0f, .z = 0.0f};
  float yaw = 0.0f;
  float yaw_vel = 0.0f;
  float pitch = 0.0f;
  float pitch_vel = 0.0f;
  float bullet_speed = 15.5f;
  uint16_t bullet_count = 0U;
  uint8_t mode = 0U;
  bool is_42mm = true;

  uint32_t primask = BspEnterCritical();
  q_wg = sys->barrel_world_quat;
  yaw = sys->yaw_world_angle;
  yaw_vel = sys->yaw_world_omega;
  pitch = sys->pitch_world_angle;
  pitch_vel = sys->pitch_world_omega;
  bullet_speed = sys->cached_bullet_speed;
  bullet_count = sys->shot_bullet_count;
  mode = sys->input.vision_mode_req;
  is_42mm = sys->tuning.shoot.is_42mm_shooter;
  BspExitCritical(primask);

  if (referee != NULL && PeripheralIsOnline(&referee->guard))
  {
    RefereeShootData sdata = {0};
    if (RefereeGetShootData(referee, &sdata) &&
        isfinite(sdata.initial_speed) && sdata.initial_speed > 8.0f &&
        sdata.initial_speed < 40.0f &&
        (!is_42mm || sdata.bullet_type == 2U || sdata.bullet_type == 0U))
    {
      bullet_speed = sdata.initial_speed;
      primask = BspEnterCritical();
      sys->cached_bullet_speed = bullet_speed;
      BspExitCritical(primask);
    }
  }

  q_wg = QuaternionNormalize(q_wg);
  out->mode = (mode <= 3U) ? mode : 0U;
  out->q[0] = q_wg.w;
  out->q[1] = q_wg.x;
  out->q[2] = q_wg.y;
  out->q[3] = q_wg.z;
  out->yaw = isfinite(yaw) ? yaw : 0.0f;
  out->yaw_velocity = isfinite(yaw_vel) ? yaw_vel : 0.0f;
  out->pitch = isfinite(pitch) ? pitch : 0.0f;
  out->pitch_velocity = isfinite(pitch_vel) ? pitch_vel : 0.0f;
  out->bullet_speed = bullet_speed;
  out->bullet_count = bullet_count;
  return true;
}

void RobotCtrlStepGimbal(RobotSystem *sys, float dt, uint32_t now_ms)
{
  if (sys == NULL || !sys->initialized || !isfinite(dt) || dt <= 0.0f)
  {
    return;
  }

  RobotInputCommand input = {0};
  RobotImuSnapshot imu = {0};
  RobotVisionCommand vision = {0};
  bool chassis_power_on = true;
  bool gimbal_power_on = true;
  float last_total_budget_w = 0.0f;
  float chassis_omega_cmd = 0.0f;
  uint32_t clear_seq = 0U;
  bool yaw_save_zero_req = false;

  uint32_t primask = BspEnterCritical();
  input = sys->input;
  imu = sys->imu;
  vision = sys->vision_cmd;
  chassis_power_on = sys->chassis_power_on;
  gimbal_power_on = sys->gimbal_power_on;
  last_total_budget_w = sys->last_power_budget_w;
  chassis_omega_cmd = sys->last_chassis_omega_cmd;
  clear_seq = sys->clear_fault_seq;
  yaw_save_zero_req = sys->yaw_save_hw_zero_req;
  sys->yaw_save_hw_zero_req = false;
  BspExitCritical(primask);

  bool clear_fault_req = (clear_seq != sys->gimbal_clear_fault_seen_seq);
  sys->gimbal_clear_fault_seen_seq = clear_seq;

  DmMotorSnapshot yaw_snap = {0};
  DmMotorSnapshot pitch_snap = {0};
  (void)DmMotorGetSnapshot(&sys->yaw_motor, &yaw_snap);
  (void)DmMotorGetSnapshot(&sys->pitch_motor, &pitch_snap);

  float yaw_ratio = SafeRatio(sys->motor_map.gimbal_yaw.reduction_ratio);
  float pitch_ratio = SafeRatio(sys->motor_map.gimbal_pitch.reduction_ratio);
  float yaw_rel =
      (yaw_snap.angle - sys->motor_map.gimbal_yaw.zero_angle) / yaw_ratio;
  float yaw_rel_omega = yaw_snap.omega / yaw_ratio;
  float pitch_rel =
      (pitch_snap.angle - sys->motor_map.gimbal_pitch.zero_angle) / pitch_ratio;
  float pitch_rel_omega = pitch_snap.omega / pitch_ratio;

  bool yaw_rel_valid =
      yaw_snap.angle_initialized && StateIsReady(yaw_snap.guard_state);

  const AppGimbalControlConfig *gcfg = &sys->tuning.gimbal;
  const AppVisionControlConfig *vcfg = &sys->tuning.vision;
  float yaw_temp = fmaxf(yaw_snap.temperature_mos, yaw_snap.temperature_rotor);
  float pitch_temp =
      fmaxf(pitch_snap.temperature_mos, pitch_snap.temperature_rotor);
  sys->gimbal_max_temp_c = fmaxf(yaw_temp, pitch_temp);

  float yaw_torque_limit =
      gcfg->yaw_torque_max *
      ComputeThermalDerateScale(yaw_temp, gcfg->dm_temp_warn_c,
                                gcfg->dm_temp_max_c);
  float pitch_torque_limit =
      gcfg->pitch_torque_max *
      ComputeThermalDerateScale(pitch_temp, gcfg->dm_temp_warn_c,
                                gcfg->dm_temp_max_c);

  bool master_active = (input.master_mode != kRobotModeSafe) &&
                       !PeripheralManagerIsEmergencyStopped();
  bool yaw_active =
      master_active &&
      (gcfg->yaw_powered_by_chassis ? chassis_power_on : gimbal_power_on);
  bool pitch_active = master_active && gimbal_power_on;

  bool use_imu = gcfg->use_imu_yaw_comp && imu.valid;
  float yaw_fb = use_imu ? (imu.chassis_yaw_continuous + yaw_rel) : yaw_rel;
  float yaw_omega_fb =
      use_imu ? (imu.chassis_yaw_rate + yaw_rel_omega) : yaw_rel_omega;

  Quaternion q_id = {.w = 1.0f, .x = 0.0f, .y = 0.0f, .z = 0.0f};
  Quaternion q_wg = ComputeBarrelWorldQuat(imu.valid ? imu.chassis_quat : q_id,
                                           yaw_rel, pitch_rel);
  float grav_z_x = 0.0f;
  float grav_z_z = 1.0f;
  float pitch_world = pitch_rel;
  bool use_3d_gravity =
      gcfg->use_imu_pitch_gravity_comp && imu.valid && yaw_rel_valid;
  if (use_3d_gravity)
  {
    float w_pitch = 0.0f;
    ExtractBarrelGravityFrame(q_wg, &w_pitch, &grav_z_x, &grav_z_z);
    if (isfinite(w_pitch) && isfinite(grav_z_x) && isfinite(grav_z_z))
    {
      pitch_world = w_pitch;
    }
    else
    {
      use_3d_gravity = false;
    }
  }

  primask = BspEnterCritical();
  sys->yaw_rel_angle = yaw_rel;
  sys->yaw_rel_valid = yaw_rel_valid;
  sys->barrel_world_quat = q_wg;
  sys->yaw_world_angle = yaw_fb;
  sys->yaw_world_omega = yaw_omega_fb;
  sys->pitch_world_angle = pitch_world;
  sys->pitch_world_omega = pitch_rel_omega;
  BspExitCritical(primask);

  if (!yaw_active)
  {
    ResetCascadePid(&sys->yaw_pos_pid, &sys->yaw_vel_pid);
    LadrcReset(&sys->yaw_vel_ladrc);
    GimbalFeedforwardReset(&sys->yaw_ff);
    ResetTdNlState(&sys->yaw_td, yaw_fb);
    sys->yaw_active = false;
    sys->yaw_target_inited = false;
    sys->yaw_using_imu = use_imu;
    sys->yaw_torque_cmd = 0.0f;
    primask = BspEnterCritical();
    sys->yaw_est_power_w = 0.0f;
    BspExitCritical(primask);
  }
  if (!pitch_active)
  {
    ResetCascadePid(&sys->pitch_pos_pid, &sys->pitch_vel_pid);
    LadrcReset(&sys->pitch_vel_ladrc);
    GimbalFeedforwardReset(&sys->pitch_ff);
    ResetTdNlState(&sys->pitch_td, pitch_rel);
    sys->pitch_active = false;
    sys->pitch_target_inited = false;
    sys->pitch_torque_cmd = 0.0f;
  }

  if (!yaw_active && !pitch_active)
  {
    sys->gimbal_active = false;
    sys->gimbal_targets_inited = false;
    sys->vision_controlling = false;
    primask = BspEnterCritical();
    sys->vision_fire_freq_hz = 0.0f;
    BspExitCritical(primask);

    (void)ServiceDmMotor(sys, &sys->yaw_motor, &sys->yaw_tx,
                         (void *)sys->motor_map.gimbal_yaw.hfdcan, false,
                         clear_fault_req, yaw_save_zero_req, gcfg->yaw_mit_kd,
                         0.0f, now_ms);
    (void)ServiceDmMotor(sys, &sys->pitch_motor, &sys->pitch_tx,
                         (void *)sys->motor_map.gimbal_pitch.hfdcan, false,
                         clear_fault_req, false, 0.0f, 0.0f, now_ms);
    return;
  }

  // 进入使能或 IMU 可用性跳变时，按轴独立无扰重锚定目标并清积分防阶跃
  if (yaw_active && (!sys->yaw_active || !sys->yaw_target_inited))
  {
    sys->yaw_target = ClampYawTargetToLimit(sys, use_imu,
                                            imu.chassis_yaw_continuous, yaw_fb);
    ResetCascadePid(&sys->yaw_pos_pid, &sys->yaw_vel_pid);
    LadrcReset(&sys->yaw_vel_ladrc);
    ResetTdNlState(&sys->yaw_td, sys->yaw_target);
    sys->yaw_target_inited = true;
    sys->yaw_using_imu = use_imu;
  }
  else if (yaw_active && sys->yaw_using_imu != use_imu)
  {
    sys->yaw_target = ClampYawTargetToLimit(sys, use_imu,
                                            imu.chassis_yaw_continuous, yaw_fb);
    ResetCascadePid(&sys->yaw_pos_pid, &sys->yaw_vel_pid);
    LadrcReset(&sys->yaw_vel_ladrc);
    ResetTdNlState(&sys->yaw_td, sys->yaw_target);
    sys->yaw_using_imu = use_imu;
  }

  if (pitch_active && (!sys->pitch_active || !sys->pitch_target_inited))
  {
    sys->pitch_target = pitch_rel;
    if (sys->gimbal_cfg.pitch_max > sys->gimbal_cfg.pitch_min)
    {
      sys->pitch_target = MathClamp(sys->pitch_target, sys->gimbal_cfg.pitch_min,
                                    sys->gimbal_cfg.pitch_max);
    }
    ResetCascadePid(&sys->pitch_pos_pid, &sys->pitch_vel_pid);
    LadrcReset(&sys->pitch_vel_ladrc);
    ResetTdNlState(&sys->pitch_td, sys->pitch_target);
    sys->pitch_target_inited = true;
  }

  bool vision_takeover = vcfg->enabled && input.vision_aim_req && vision.valid &&
                         (vision.mode == 1U || vision.mode == 2U);
  float yaw_pos_ref = sys->yaw_target;
  float yaw_ref_omega = 0.0f;
  float yaw_ref_accel = 0.0f;
  float pitch_pos_ref = sys->pitch_target;
  float pitch_ref_omega = 0.0f;
  float pitch_ref_accel = 0.0f;
  float vision_fire_freq = 0.0f;

  if (vision_takeover)
  {
    if (yaw_active)
    {
      float yaw_err = MathWrapPi(vision.yaw - yaw_fb);
      float raw_yaw_target = yaw_fb + yaw_err;
      float clamped_yaw_target = ClampYawTargetToLimit(
          sys, use_imu, imu.chassis_yaw_continuous, raw_yaw_target);
      bool yaw_clamped = (clamped_yaw_target != raw_yaw_target);
      sys->yaw_target = clamped_yaw_target;
      yaw_pos_ref = sys->yaw_target;
      yaw_ref_omega = yaw_clamped ? 0.0f : vision.yaw_velocity;
      yaw_ref_accel =
          yaw_clamped ? 0.0f
                      : ((vcfg->max_yaw_accel_ff > 0.0f)
                             ? MathClamp(vision.yaw_acceleration,
                                         -vcfg->max_yaw_accel_ff,
                                         vcfg->max_yaw_accel_ff)
                             : vision.yaw_acceleration);
      sys->yaw_td.x1 = sys->yaw_target;
      sys->yaw_td.x2 = yaw_ref_omega;
      sys->yaw_td.fh = yaw_ref_accel;
    }

    if (pitch_active)
    {
      float pitch_offset = pitch_world - pitch_rel;
      sys->pitch_target = vision.pitch - pitch_offset;
      if (sys->gimbal_cfg.pitch_max > sys->gimbal_cfg.pitch_min)
      {
        sys->pitch_target = MathClamp(sys->pitch_target,
                                      sys->gimbal_cfg.pitch_min,
                                      sys->gimbal_cfg.pitch_max);
      }
      pitch_pos_ref = sys->pitch_target;
      pitch_ref_omega = vision.pitch_velocity;
      pitch_ref_accel =
          (vcfg->max_pitch_accel_ff > 0.0f)
              ? MathClamp(vision.pitch_acceleration, -vcfg->max_pitch_accel_ff,
                          vcfg->max_pitch_accel_ff)
              : vision.pitch_acceleration;
      sys->pitch_td.x1 = sys->pitch_target;
      sys->pitch_td.x2 = pitch_ref_omega;
      sys->pitch_td.fh = pitch_ref_accel;
    }

    if (yaw_active && pitch_active && vision.mode == 2U &&
        vcfg->allow_auto_fire)
    {
      float max_freq = (sys->shoot_cfg.max_frequency > 0.0f)
                           ? sys->shoot_cfg.max_frequency
                           : 1.0f;
      if (vision.fire_rate_hz == 0U)
      {
        vision_fire_freq = max_freq;
      }
      else
      {
        float req = (float)vision.fire_rate_hz;
        vision_fire_freq = (req < max_freq) ? req : max_freq;
      }
    }
    sys->vision_controlling = true;
  }
  else
  {
    if (sys->vision_controlling)
    {
      if (yaw_active)
      {
        sys->yaw_target = ClampYawTargetToLimit(
            sys, use_imu, imu.chassis_yaw_continuous, yaw_fb);
        ResetTdNlState(&sys->yaw_td, sys->yaw_target);
      }
      if (pitch_active)
      {
        sys->pitch_target =
            (sys->gimbal_cfg.pitch_max > sys->gimbal_cfg.pitch_min)
                ? MathClamp(pitch_rel, sys->gimbal_cfg.pitch_min,
                            sys->gimbal_cfg.pitch_max)
                : pitch_rel;
        ResetTdNlState(&sys->pitch_td, sys->pitch_target);
      }
      sys->vision_controlling = false;
    }

    if (yaw_active)
    {
      float prev_yaw_target = sys->yaw_target;
      if (isfinite(input.yaw_delta))
      {
        sys->yaw_target += input.yaw_delta;
      }
      // 无 IMU 云台跟随虚拟世界系解耦：扣除底盘旋转角速度避免无限自旋发散
      if (!use_imu && input.chassis_mode == kRobotChassisFollow &&
          isfinite(chassis_omega_cmd))
      {
        sys->yaw_target -= chassis_omega_cmd * dt;
      }
      sys->yaw_target = ClampYawTargetToLimit(
          sys, use_imu, imu.chassis_yaw_continuous, sys->yaw_target);
      yaw_pos_ref = sys->yaw_target;
      yaw_ref_omega = (sys->yaw_target - prev_yaw_target) / dt;
      if (sys->yaw_td.r > 0.0f && sys->yaw_td.h > 0.0f)
      {
        TdNlUpdate(&sys->yaw_td, sys->yaw_target, dt);
        yaw_pos_ref = sys->yaw_td.x1;
        yaw_ref_omega = sys->yaw_td.x2;
      }
      float clamped_yaw_ref = ClampYawTargetToLimit(
          sys, use_imu, imu.chassis_yaw_continuous, yaw_pos_ref);
      if (clamped_yaw_ref != yaw_pos_ref)
      {
        yaw_pos_ref = clamped_yaw_ref;
        yaw_ref_omega = 0.0f;
      }
    }

    if (pitch_active)
    {
      float prev_pitch_target = sys->pitch_target;
      if (isfinite(input.pitch_delta))
      {
        sys->pitch_target += input.pitch_delta;
      }
      if (sys->gimbal_cfg.pitch_max > sys->gimbal_cfg.pitch_min)
      {
        sys->pitch_target = MathClamp(sys->pitch_target,
                                      sys->gimbal_cfg.pitch_min,
                                      sys->gimbal_cfg.pitch_max);
      }
      pitch_pos_ref = sys->pitch_target;
      pitch_ref_omega = (sys->pitch_target - prev_pitch_target) / dt;
      if (sys->pitch_td.r > 0.0f && sys->pitch_td.h > 0.0f)
      {
        TdNlUpdate(&sys->pitch_td, sys->pitch_target, dt);
        pitch_pos_ref = sys->pitch_td.x1;
        pitch_ref_omega = sys->pitch_td.x2;
        if (sys->pitch_ff.config.enabled &&
            sys->pitch_ff.config.enable_dynamic_ff)
        {
          pitch_ref_accel = sys->pitch_td.fh;
        }
      }
      if (sys->gimbal_cfg.pitch_max > sys->gimbal_cfg.pitch_min)
      {
        float clamped_ref = MathClamp(pitch_pos_ref, sys->gimbal_cfg.pitch_min,
                                      sys->gimbal_cfg.pitch_max);
        if (clamped_ref != pitch_pos_ref)
        {
          pitch_pos_ref = clamped_ref;
          pitch_ref_accel = 0.0f;
        }
      }
    }
  }

  primask = BspEnterCritical();
  sys->vision_fire_freq_hz = vision_fire_freq;
  BspExitCritical(primask);

  float yaw_torque = 0.0f;
  float yaw_est_power = 0.0f;
  if (yaw_active && StateIsEnabled(yaw_snap.guard_state))
  {
    GimbalFeedforwardOutput yaw_ff_out = GimbalFeedforwardCalculate(
        &sys->yaw_ff, yaw_ref_omega, yaw_ref_accel, yaw_rel, dt);
    if (gcfg->use_ladrc_vel_loop)
    {
      yaw_torque = ComputeCascadeLadrcTorque(
          &sys->yaw_pos_pid, &sys->yaw_vel_ladrc, yaw_pos_ref, yaw_fb,
          yaw_omega_fb, yaw_ff_out.omega_ff, yaw_ref_accel, yaw_ff_out.dist_ff,
          yaw_torque_limit);
    }
    else
    {
      yaw_torque = ComputeCascadeTorque(
          &sys->yaw_pos_pid, &sys->yaw_vel_pid, yaw_pos_ref, yaw_fb,
          yaw_omega_fb, yaw_ff_out.omega_ff, yaw_ff_out.output_ff,
          yaw_torque_limit);
    }

    if (gcfg->yaw_powered_by_chassis)
    {
      // 必须使用电机自身输出轴角速度 yaw_snap.omega，避免小陀螺工况漏算反电动势与机械功
      float yaw_shaft_omega = yaw_snap.omega;
      float yaw_rail_budget = (last_total_budget_w > 0.0f)
                                  ? last_total_budget_w
                                  : sys->tuning.chassis.fallback_power_limit;
      if (yaw_rail_budget > 0.0f)
      {
        float yaw_alloc_torque = yaw_torque;
        (void)PowerAllocate(&gcfg->yaw_power_model, &yaw_torque,
                            &yaw_shaft_omega, NULL, 1U, yaw_rail_budget,
                            kPowerAllocProportional, &yaw_alloc_torque);
        if (yaw_alloc_torque != yaw_torque)
        {
          if (gcfg->use_ladrc_vel_loop)
          {
            LadrcTrackTotalOutput(&sys->yaw_vel_ladrc, yaw_alloc_torque);
          }
          else if (sys->yaw_vel_pid.is_antiwindup_enabled &&
                   sys->yaw_vel_pid.inv_dt > 0.0f)
          {
            PidTrackOutput(&sys->yaw_vel_pid, yaw_alloc_torque - yaw_torque,
                           sys->yaw_vel_pid.inv_dt);
          }
          yaw_torque = yaw_alloc_torque;
        }
      }
      yaw_est_power = PowerEstimateMotor(&gcfg->yaw_power_model, yaw_torque,
                                         yaw_shaft_omega);
    }
  }
  else
  {
    ResetCascadePid(&sys->yaw_pos_pid, &sys->yaw_vel_pid);
    LadrcReset(&sys->yaw_vel_ladrc);
    GimbalFeedforwardReset(&sys->yaw_ff);
    sys->yaw_target = ClampYawTargetToLimit(sys, use_imu,
                                            imu.chassis_yaw_continuous, yaw_fb);
    ResetTdNlState(&sys->yaw_td, sys->yaw_target);
  }

  float pitch_torque = 0.0f;
  if (pitch_active && StateIsEnabled(pitch_snap.guard_state))
  {
    GimbalFeedforwardOutput pitch_ff_out = GimbalFeedforwardCalculate(
        &sys->pitch_ff, pitch_ref_omega, pitch_ref_accel, pitch_rel, dt);
    if (sys->pitch_ff.config.enabled &&
        HasPitchGravityCompConfig(&gcfg->pitch_gravity_comp))
    {
      GravityCompOutput gcomp =
          use_3d_gravity
              ? GravityCompCalculate3D(&gcfg->pitch_gravity_comp, pitch_rel,
                                       grav_z_x, grav_z_z)
              : GravityCompCalculate(&gcfg->pitch_gravity_comp, pitch_rel);
      if (sys->pitch_ff.config.enable_gravity_ff)
      {
        float z0 = isfinite(sys->pitch_ff.config.gravity_zero_angle)
                       ? sys->pitch_ff.config.gravity_zero_angle
                       : 0.0f;
        float kg = isfinite(sys->pitch_ff.config.kg_gravity)
                       ? sys->pitch_ff.config.kg_gravity
                       : 0.0f;
        pitch_ff_out.dist_ff -= kg * cosf(pitch_rel + z0);
      }
      pitch_ff_out.dist_ff += gcomp.total_torque;
      if (sys->pitch_ff.config.output_ff_limit > 0.0f)
      {
        pitch_ff_out.dist_ff =
            MathClamp(pitch_ff_out.dist_ff,
                      -sys->pitch_ff.config.output_ff_limit,
                      sys->pitch_ff.config.output_ff_limit);
      }
      float total_ff = pitch_ff_out.accel_ff + pitch_ff_out.dist_ff;
      if (sys->pitch_ff.config.output_ff_limit > 0.0f)
      {
        total_ff = MathClamp(total_ff, -sys->pitch_ff.config.output_ff_limit,
                             sys->pitch_ff.config.output_ff_limit);
      }
      pitch_ff_out.output_ff = total_ff;
    }
    else if (use_3d_gravity && sys->pitch_ff.config.enabled &&
             sys->pitch_ff.config.enable_gravity_ff)
    {
      float z0 = isfinite(sys->pitch_ff.config.gravity_zero_angle)
                     ? sys->pitch_ff.config.gravity_zero_angle
                     : 0.0f;
      float kg = isfinite(sys->pitch_ff.config.kg_gravity)
                     ? sys->pitch_ff.config.kg_gravity
                     : 0.0f;
      float grav_2d = kg * cosf(pitch_rel + z0);
      // 精确三维重力切向投影：消除侧坡 (roll != 0) 下 atan2f 丢失的 cos(roll) 衰减因子
      float grav_3d = kg * (cosf(z0) * grav_z_z - sinf(z0) * grav_z_x);
      pitch_ff_out.dist_ff += (grav_3d - grav_2d);
      float total_ff = pitch_ff_out.accel_ff + pitch_ff_out.dist_ff;
      if (sys->pitch_ff.config.output_ff_limit > 0.0f)
      {
        total_ff = MathClamp(total_ff, -sys->pitch_ff.config.output_ff_limit,
                             sys->pitch_ff.config.output_ff_limit);
      }
      pitch_ff_out.output_ff = total_ff;
    }

    if (gcfg->use_ladrc_vel_loop)
    {
      float pitch_ladrc_accel_ff =
          sys->pitch_ff.config.enabled ? sys->pitch_ff.accel_filtered : 0.0f;
      pitch_torque = ComputeCascadeLadrcTorque(
          &sys->pitch_pos_pid, &sys->pitch_vel_ladrc, pitch_pos_ref, pitch_rel,
          pitch_rel_omega, pitch_ff_out.omega_ff, pitch_ladrc_accel_ff,
          pitch_ff_out.dist_ff, pitch_torque_limit);
    }
    else
    {
      pitch_torque = ComputeCascadeTorque(
          &sys->pitch_pos_pid, &sys->pitch_vel_pid, pitch_pos_ref, pitch_rel,
          pitch_rel_omega, pitch_ff_out.omega_ff, pitch_ff_out.output_ff,
          pitch_torque_limit);
    }
  }
  else
  {
    ResetCascadePid(&sys->pitch_pos_pid, &sys->pitch_vel_pid);
    LadrcReset(&sys->pitch_vel_ladrc);
    GimbalFeedforwardReset(&sys->pitch_ff);
    sys->pitch_target =
        (sys->gimbal_cfg.pitch_max > sys->gimbal_cfg.pitch_min)
            ? MathClamp(pitch_rel, sys->gimbal_cfg.pitch_min,
                        sys->gimbal_cfg.pitch_max)
            : pitch_rel;
    ResetTdNlState(&sys->pitch_td, sys->pitch_target);
  }

  primask = BspEnterCritical();
  sys->yaw_est_power_w = yaw_est_power;
  BspExitCritical(primask);

  sys->yaw_torque_cmd = yaw_torque;
  sys->pitch_torque_cmd = pitch_torque;
  sys->yaw_active = yaw_active;
  sys->pitch_active = pitch_active;
  sys->gimbal_active = yaw_active || pitch_active;
  sys->gimbal_targets_inited = sys->yaw_target_inited && sys->pitch_target_inited;
  sys->vision_controlling = vision_takeover && sys->gimbal_active;

  (void)ServiceDmMotor(sys, &sys->yaw_motor, &sys->yaw_tx,
                       (void *)sys->motor_map.gimbal_yaw.hfdcan, yaw_active,
                       clear_fault_req, yaw_save_zero_req, gcfg->yaw_mit_kd,
                       yaw_torque, now_ms);
  (void)ServiceDmMotor(sys, &sys->pitch_motor, &sys->pitch_tx,
                       (void *)sys->motor_map.gimbal_pitch.hfdcan, pitch_active,
                       clear_fault_req, false, 0.0f, pitch_torque, now_ms);
}

void RobotCtrlStepChassis(RobotSystem *sys, const RefereeObject *referee,
                          float dt, uint32_t now_ms)
{
  (void)now_ms;
  if (sys == NULL || !sys->initialized || !isfinite(dt) || dt <= 0.0f)
  {
    return;
  }

  RobotInputCommand input = {0};
  RobotImuSnapshot imu = {0};
  float yaw_rel = 0.0f;
  bool yaw_rel_valid = false;
  bool chassis_power_on = true;
  float yaw_est_power_w = 0.0f;
  float dial_est_power_w = 0.0f;

  uint32_t primask = BspEnterCritical();
  input = sys->input;
  imu = sys->imu;
  yaw_rel = sys->yaw_rel_angle;
  yaw_rel_valid = sys->yaw_rel_valid;
  chassis_power_on = sys->chassis_power_on;
  yaw_est_power_w = sys->yaw_est_power_w;
  dial_est_power_w = sys->dial_est_power_w;
  BspExitCritical(primask);

  if (referee != NULL)
  {
    ReadRefereePowerPorts(referee, &chassis_power_on, NULL, NULL);
    primask = BspEnterCritical();
    sys->chassis_power_on = chassis_power_on;
    BspExitCritical(primask);
  }

  bool active = (input.master_mode != kRobotModeSafe) &&
                (input.chassis_mode != kRobotChassisDisabled) &&
                chassis_power_on && !PeripheralManagerIsEmergencyStopped();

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
    sys->ramp_vx_gimbal = 0.0f;
    sys->ramp_vy_gimbal = 0.0f;
    sys->ramp_omega.value = 0.0f;
    sys->chassis_active = false;
    primask = BspEnterCritical();
    sys->last_power_budget_w = 0.0f;
    sys->last_wheels_power_budget_w = 0.0f;
    sys->last_chassis_est_power_w = 0.0f;
    sys->last_chassis_omega_cmd = 0.0f;
    BspExitCritical(primask);
    DjiMotorPackCurrentGroup(group, kAppWheelCount,
                             sys->motor_map.chassis[0].tx_id, tx_data);
    (void)SendCanFrame(&sys->bus, (void *)sys->motor_map.chassis[0].hfdcan,
                       sys->motor_map.chassis[0].tx_id, tx_data);
    return;
  }

  const AppChassisControlConfig *ccfg = &sys->tuning.chassis;

  DjiMotorSnapshot wheel_snaps[kAppWheelCount];
  bool wheel_enabled[kAppWheelCount] = {false};
  float max_wheel_temp = 0.0f;
  // 1. 采集原子快照并请求使能就绪的 M3508（同步记录使能后状态防首拍误判离线）
  for (uint8_t i = 0U; i < (uint8_t)kAppWheelCount; ++i)
  {
    memset(&wheel_snaps[i], 0, sizeof(wheel_snaps[i]));
    (void)DjiMotorGetSnapshot(&sys->chassis_motors[i], &wheel_snaps[i]);
    if (wheel_snaps[i].temperature > max_wheel_temp)
    {
      max_wheel_temp = wheel_snaps[i].temperature;
    }
    bool is_enabled = StateIsEnabled(wheel_snaps[i].guard_state);
    if (StateIsReady(wheel_snaps[i].guard_state) && !is_enabled)
    {
      is_enabled = DjiMotorEnable(&sys->chassis_motors[i]);
    }
    wheel_enabled[i] = is_enabled;
  }
  sys->chassis_max_temp_c = max_wheel_temp;

  // 2. 底盘协调角速度目标（纵深防御：存在 Yaw 软限位或禁用小陀螺时强制回退跟随）
  RobotChassisMode eff_mode =
      (input.chassis_mode == kRobotChassisSpin && !IsSpinAllowed(sys))
          ? kRobotChassisFollow
          : input.chassis_mode;
  float theta = yaw_rel_valid ? MathWrapPi(yaw_rel) : 0.0f;
  float omega_target = 0.0f;
  if (eff_mode == kRobotChassisFollow && yaw_rel_valid)
  {
    // yaw_rel = yaw_gimbal - yaw_chassis; 当 yaw_rel > 0 时底盘需逆时针(+omega)追随
    omega_target = PidCalculate(&sys->follow_pid, 0.0f, -theta);
  }
  else if (eff_mode == kRobotChassisSpin)
  {
    omega_target = ccfg->spin_omega;
  }
  else
  {
    PidReset(&sys->follow_pid);
    omega_target = 0.0f;
  }

  float omega_cmd =
      MotionRampUpdate(&sys->ramp_omega, omega_target, ccfg->omega_rise_rate,
                       ccfg->omega_fall_rate, dt);
  omega_cmd = MathClamp(omega_cmd, -sys->chassis_cfg.max_omega,
                        sys->chassis_cfg.max_omega);

  // 3. 在云台系执行二维矢量加减速斜坡，再带小陀螺相位超前旋转至底盘系
  UpdateGimbalFrameVelocityRamp(
      &sys->ramp_vx_gimbal, &sys->ramp_vy_gimbal, input.vx_gimbal,
      input.vy_gimbal, sys->chassis_cfg.max_speed, ccfg->vx_rise_rate,
      ccfg->vx_fall_rate, ccfg->vy_rise_rate, ccfg->vy_fall_rate, dt);

  float lead_s =
      (isfinite(ccfg->spin_phase_lead_s) && ccfg->spin_phase_lead_s > 0.0f)
          ? ccfg->spin_phase_lead_s
          : 0.0f;
  float omega_lead = (imu.valid && isfinite(imu.chassis_yaw_rate))
                         ? imu.chassis_yaw_rate
                         : omega_cmd;
  float theta_rot =
      yaw_rel_valid ? MathWrapPi(theta - omega_lead * lead_s) : 0.0f;
  float cos_t = cosf(theta_rot);
  float sin_t = sinf(theta_rot);
  float vx_cmd = sys->ramp_vx_gimbal * cos_t - sys->ramp_vy_gimbal * sin_t;
  float vy_cmd = sys->ramp_vx_gimbal * sin_t + sys->ramp_vy_gimbal * cos_t;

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

  // 5. 执行 1 阶 LADRC 速度环并按温度线性降额限幅期望电流
  float max_wheel_cur[kAppWheelCount] = {0};
  float desired_currents[kAppWheelCount] = {0};
  float measured_omegas[kAppWheelCount] = {0};
  PowerMotorModel models[kAppWheelCount];
  for (uint8_t i = 0U; i < (uint8_t)kAppWheelCount; ++i)
  {
    if (wheel_enabled[i])
    {
      float scale = ComputeThermalDerateScale(wheel_snaps[i].temperature,
                                              ccfg->motor_temp_warn_c,
                                              ccfg->motor_temp_max_c);
      max_wheel_cur[i] = kDjiM3508MotorCurrentLimitA * scale;
      sys->chassis_motors[i].state.given_omega = desired_rotor_omega[i];
      DjiMotorCurrentCalculateWithFeedback(&sys->chassis_motors[i],
                                           wheel_snaps[i].continuous_angle,
                                           wheel_snaps[i].omega);
      desired_currents[i] =
          MathClamp(sys->chassis_motors[i].state.given_current,
                    -max_wheel_cur[i], max_wheel_cur[i]);
      measured_omegas[i] = wheel_snaps[i].omega;
      models[i] = ccfg->motor_power_model;
    }
    else
    {
      max_wheel_cur[i] = 0.0f;
      sys->chassis_motors[i].state.given_omega = 0.0f;
      sys->chassis_motors[i].state.given_current = 0.0f;
      desired_currents[i] = 0.0f;
      measured_omegas[i] = 0.0f;
      memset(&models[i], 0, sizeof(models[i]));
    }
  }

  // 6. 裁判系统缓冲能量功率预算与等比例缩放分配（保留麦轮合外力方向）
  float ref_limit = ccfg->fallback_power_limit;
  float ref_buffer = ccfg->fallback_buffer_energy;
  if (referee != NULL && PeripheralIsOnline(&referee->guard))
  {
    RefereeGameRobotState rstate = {0};
    RefereePowerHeatData pheat = {0};
    if (RefereeGetRobotState(referee, &rstate) &&
        RefereeGetPowerHeat(referee, &pheat) &&
        rstate.chassis_power_limit > 0U)
    {
      ref_limit = (float)rstate.chassis_power_limit;
      ref_buffer = (float)pheat.buffer_energy;
    }
  }
  float total_budget =
      PowerBudgetUpdateRefereeOnly(&sys->power_budget, ref_limit, ref_buffer);
  float yaw_power =
      (sys->tuning.gimbal.yaw_powered_by_chassis && isfinite(yaw_est_power_w) &&
       yaw_est_power_w > 0.0f)
          ? yaw_est_power_w
          : 0.0f;
  float dial_power =
      (sys->tuning.shoot.dial_powered_by_chassis && isfinite(dial_est_power_w) &&
       dial_est_power_w > 0.0f)
          ? dial_est_power_w
          : 0.0f;
  float wheels_budget = fmaxf(0.0f, total_budget - yaw_power - dial_power);

  float allocated_currents[kAppWheelCount] = {0};
  if (wheels_budget > 0.0f)
  {
    (void)PowerAllocate(models, desired_currents, measured_omegas, NULL,
                        kAppWheelCount, wheels_budget, kPowerAllocProportional,
                        allocated_currents);
  }

  // 7. 二次热保护限幅、回灌实际执行电流防 LESO 饱和并打包发送 0x200
  for (uint8_t i = 0U; i < (uint8_t)kAppWheelCount; ++i)
  {
    float clamped = MathClamp(allocated_currents[i], -max_wheel_cur[i],
                              max_wheel_cur[i]);
    sys->chassis_motors[i].state.given_current = clamped;
    sys->last_allocated_currents[i] = clamped;
    DjiMotorTrackOutput(&sys->chassis_motors[i], clamped);
  }

  float wheels_est_power = PowerEstimateTotal(
      models, sys->last_allocated_currents, measured_omegas, kAppWheelCount);
  primask = BspEnterCritical();
  sys->last_power_budget_w = total_budget;
  sys->last_wheels_power_budget_w = wheels_budget;
  sys->last_chassis_est_power_w = wheels_est_power + yaw_power + dial_power;
  sys->last_chassis_omega_cmd = omega_cmd;
  BspExitCritical(primask);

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
  if (referee == NULL || !PeripheralIsOnline(&referee->guard))
  {
    return scfg->allow_fire_without_referee;
  }
  RefereeGameRobotState rstate = {0};
  RefereePowerHeatData pheat = {0};
  if (!RefereeGetRobotState(referee, &rstate) ||
      !RefereeGetPowerHeat(referee, &pheat) ||
      rstate.shooter_barrel_heat_limit == 0U)
  {
    return scfg->allow_fire_without_referee;
  }
  uint16_t limit = rstate.shooter_barrel_heat_limit;
  uint16_t heat = scfg->is_42mm_shooter ? pheat.shooter_42mm_barrel_heat
                                        : pheat.shooter_17mm_barrel_heat;
  // 使用 <= 允许满热量上限时的首发射击（如 42mm 一级 limit=100、margin=100、heat=0）
  return (uint32_t)heat + (uint32_t)scfg->heat_margin <= (uint32_t)limit;
}

void RobotCtrlStepShoot(RobotSystem *sys, const RefereeObject *referee,
                        float dt, uint32_t now_ms)
{
  if (sys == NULL || !sys->initialized || !isfinite(dt) || dt <= 0.0f)
  {
    return;
  }

  RobotInputCommand input = {0};
  bool chassis_power_on = true;
  bool shoot_power_on = true;
  float last_total_budget_w = 0.0f;
  float yaw_est_power_w = 0.0f;
  uint32_t clear_seq = 0U;

  uint32_t primask = BspEnterCritical();
  input = sys->input;
  chassis_power_on = sys->chassis_power_on;
  shoot_power_on = sys->shoot_power_on;
  last_total_budget_w = sys->last_power_budget_w;
  yaw_est_power_w = sys->yaw_est_power_w;
  clear_seq = sys->clear_fault_seq;
  sys->latched_single_fire = false;
  sys->latched_manual_unjam = false;
  sys->input.fire_single_pulse = false;
  sys->input.manual_unjam_pulse = false;
  sys->input.clear_fault_pulse = false;
  BspExitCritical(primask);

  bool clear_fault_req = (clear_seq != sys->shoot_clear_fault_seen_seq);
  sys->shoot_clear_fault_seen_seq = clear_seq;

  if (referee != NULL)
  {
    ReadRefereePowerPorts(referee, &chassis_power_on, NULL, &shoot_power_on);
    primask = BspEnterCritical();
    sys->chassis_power_on = chassis_power_on;
    sys->shoot_power_on = shoot_power_on;
    BspExitCritical(primask);
  }

  const AppShootControlConfig *scfg = &sys->tuning.shoot;
  bool master_active = (input.master_mode != kRobotModeSafe) &&
                       !PeripheralManagerIsEmergencyStopped();
  bool friction_active = master_active && shoot_power_on;
  bool dial_active =
      master_active &&
      (scfg->dial_powered_by_chassis ? chassis_power_on : shoot_power_on);

  DjiMotor *fric_group[kAppFrictionCount] = {
      &sys->friction_motors[kAppFrictionLeft],
      &sys->friction_motors[kAppFrictionRight],
  };
  uint8_t fric_tx[8] = {0};

  DjiMotorSnapshot fric_snaps[kAppFrictionCount];
  DmMotorSnapshot dial_snap = {0};
  for (uint8_t i = 0U; i < (uint8_t)kAppFrictionCount; ++i)
  {
    memset(&fric_snaps[i], 0, sizeof(fric_snaps[i]));
    (void)DjiMotorGetSnapshot(&sys->friction_motors[i], &fric_snaps[i]);
  }
  (void)DmMotorGetSnapshot(&sys->dial_motor, &dial_snap);

  float dial_temp =
      fmaxf(dial_snap.temperature_mos, dial_snap.temperature_rotor);
  float fric_max_temp = fmaxf(fric_snaps[kAppFrictionLeft].temperature,
                              fric_snaps[kAppFrictionRight].temperature);
  sys->shoot_max_temp_c = fmaxf(fric_max_temp, dial_temp);

  // 1. 摩擦轮双机在线门控与无减速箱 M3508 单向驱动 LADRC 闭环（禁止负电流主动刹车）
  bool fric_healthy =
      StateIsReady(fric_snaps[kAppFrictionLeft].guard_state) &&
      StateIsReady(fric_snaps[kAppFrictionRight].guard_state);
  float left_omega =
      fric_snaps[kAppFrictionLeft].omega /
      SafeRatio(
          sys->motor_map.shoot_friction[kAppFrictionLeft].reduction_ratio);
  float right_omega =
      fric_snaps[kAppFrictionRight].omega /
      SafeRatio(
          sys->motor_map.shoot_friction[kAppFrictionRight].reduction_ratio);
  float coast_omega =
      fric_healthy ? fmaxf(0.0f, fminf(left_omega, right_omega)) : 0.0f;

  bool fric_cmd_on = friction_active && input.friction_enabled &&
                     fric_healthy && (sys->shoot_cfg.friction_omega > 2.0f);
  float fric_target_omega = 0.0f;

  if (!fric_cmd_on)
  {
    for (uint8_t i = 0U; i < (uint8_t)kAppFrictionCount; ++i)
    {
      DjiMotorDisable(&sys->friction_motors[i]);
      DjiMotorSetLadrcFeedforward(&sys->friction_motors[i], 0.0f, 0.0f, 0.0f);
    }
    sys->friction_ramp.value = coast_omega;
    sys->prev_friction_target_omega = coast_omega;
    sys->friction_ready = false;
  }
  else
  {
    float prev_fric_omega = sys->prev_friction_target_omega;
    float target = sys->shoot_cfg.friction_omega;
    if (target < sys->friction_ramp.value)
    {
      sys->friction_ramp.value = target;
      prev_fric_omega = target;
      fric_target_omega = target;
    }
    else
    {
      fric_target_omega = MotionRampUpdate(
          &sys->friction_ramp, target, scfg->friction_ramp_rise_rate,
          scfg->friction_ramp_rise_rate, dt);
    }
    sys->prev_friction_target_omega = fric_target_omega;
    float fric_ref_accel =
        (dt > 0.0f && isfinite(dt))
            ? fmaxf(0.0f, (fric_target_omega - prev_fric_omega) / dt)
            : 0.0f;

    for (uint8_t i = 0U; i < (uint8_t)kAppFrictionCount; ++i)
    {
      if (StateIsReady(fric_snaps[i].guard_state) &&
          !StateIsEnabled(fric_snaps[i].guard_state))
      {
        (void)DjiMotorEnable(&sys->friction_motors[i]);
      }
      float red = SafeRatio(sys->motor_map.shoot_friction[i].reduction_ratio);
      DjiMotorSetLadrcFeedforward(&sys->friction_motors[i], 0.0f,
                                  fric_ref_accel * red, 0.0f);
      sys->friction_motors[i].state.given_omega = fric_target_omega * red;
      DjiMotorCurrentCalculateWithFeedback(&sys->friction_motors[i],
                                           fric_snaps[i].continuous_angle,
                                           fric_snaps[i].omega);
      float limit =
          kDjiM3508MotorCurrentLimitA *
          ComputeThermalDerateScale(fric_snaps[i].temperature,
                                    scfg->friction_temp_warn_c,
                                    scfg->friction_temp_max_c);
      float clamped =
          MathClamp(sys->friction_motors[i].state.given_current, 0.0f, limit);
      sys->friction_motors[i].state.given_current = clamped;
      DjiMotorTrackOutput(&sys->friction_motors[i], clamped);
    }

    sys->friction_ready =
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

  // 2. 拨弹盘 DM4310 位置/速度串级控制、单发窗口、热量拦截与卡弹重试上限
  float dial_ratio = SafeRatio(sys->motor_map.shoot_dial.reduction_ratio);
  float dial_angle =
      (dial_snap.angle - sys->motor_map.shoot_dial.zero_angle) / dial_ratio;
  float dial_omega = dial_snap.omega / dial_ratio;
  float dial_torque_limit =
      scfg->dial_torque_max *
      ComputeThermalDerateScale(dial_temp, scfg->dial_temp_warn_c,
                                scfg->dial_temp_max_c);

  if (!dial_active)
  {
    ResetCascadePid(&sys->dial_pos_pid, &sys->dial_vel_pid);
    MotionTrajectoryReset(&sys->dial_traj, dial_angle,
                          scfg->dial_shot_duration_s);
    sys->dial_target_inited = false;
    sys->dial_state = kRobotDialIdle;
    sys->jam_timer_active = false;
    sys->single_fire_pending = false;
    sys->dial_shot_in_progress = false;
    sys->jam_retry_count = 0U;
    sys->dial_jam_locked = false;
    sys->dial_torque_cmd = 0.0f;
    sys->friction_active = friction_active;
    sys->dial_active = false;
    sys->shoot_active = friction_active;
    primask = BspEnterCritical();
    sys->dial_est_power_w = 0.0f;
    BspExitCritical(primask);

    (void)ServiceDmMotor(sys, &sys->dial_motor, &sys->dial_tx,
                         (void *)sys->motor_map.shoot_dial.hfdcan, false,
                         clear_fault_req, false, 0.0f, 0.0f, now_ms);
    return;
  }

  float dial_torque = 0.0f;
  float dial_est_power = 0.0f;
  if (StateIsEnabled(dial_snap.guard_state))
  {
    if (!sys->dial_active || !sys->dial_target_inited)
    {
      sys->dial_target_angle = dial_angle;
      MotionTrajectoryReset(&sys->dial_traj, sys->dial_target_angle,
                            scfg->dial_shot_duration_s);
      sys->dial_target_inited = true;
      sys->dial_state = kRobotDialIdle;
      sys->jam_timer_active = false;
      sys->single_fire_pending = false;
      sys->dial_shot_in_progress = false;
      ResetCascadePid(&sys->dial_pos_pid, &sys->dial_vel_pid);
    }

    float vision_fire_freq = 0.0f;
    primask = BspEnterCritical();
    vision_fire_freq = sys->vision_fire_freq_hz;
    BspExitCritical(primask);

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
    uint32_t auto_period_ms = burst_period_ms;
    if (!input.fire_burst_hold && vision_fire_freq > 0.0f)
    {
      auto_period_ms = (uint32_t)(1000.0f / vision_fire_freq);
      if (auto_period_ms < burst_period_ms)
      {
        auto_period_ms = burst_period_ms;
      }
      if (auto_period_ms == 0U)
      {
        auto_period_ms = 1U;
      }
    }

    if (input.fire_single_pulse && !sys->dial_jam_locked)
    {
      sys->single_fire_pending = true;
      sys->single_fire_request_ms = now_ms;
    }
    if (!input.friction_enabled)
    {
      sys->single_fire_pending = false;
    }
    else if (sys->single_fire_pending && scfg->single_fire_window_ms > 0U &&
             (uint32_t)(now_ms - sys->single_fire_request_ms) >
                 scfg->single_fire_window_ms)
    {
      sys->single_fire_pending = false;
    }

    if (sys->dial_state == kRobotDialUnjamming)
    {
      if ((uint32_t)(now_ms - sys->unjam_start_ms) >= scfg->unjam_duration_ms)
      {
        sys->dial_state = kRobotDialIdle;
        sys->dial_target_angle = dial_angle;
        MotionTrajectoryReset(&sys->dial_traj, sys->dial_target_angle,
                              scfg->dial_shot_duration_s);
        sys->jam_timer_active = false;
      }
    }
    else
    {
      if (sys->dial_shot_in_progress &&
          fabsf(sys->dial_target_angle - dial_angle) <=
              0.5f * scfg->jam_angle_err_rad)
      {
        sys->dial_shot_in_progress = false;
        sys->jam_retry_count = 0U;
      }

      if (input.manual_unjam_pulse)
      {
        sys->dial_jam_locked = false;
        sys->jam_retry_count = 0U;
        sys->single_fire_pending = false;
        sys->dial_shot_in_progress = false;
        sys->dial_state = kRobotDialUnjamming;
        sys->unjam_start_ms = now_ms;
        sys->dial_target_angle = dial_angle - scfg->unjam_reverse_angle;
        MotionTrajectoryReset(&sys->dial_traj, sys->dial_target_angle,
                              scfg->dial_shot_duration_s);
        sys->jam_timer_active = false;
      }
      else if (!sys->dial_jam_locked)
      {
        if (sys->friction_ready && heat_ok && feed_step > 0.0f)
        {
          if (sys->single_fire_pending)
          {
            sys->dial_target_angle += feed_step;
            sys->last_burst_shot_ms = now_ms;
            sys->single_fire_pending = false;
            sys->dial_shot_in_progress = true;
            primask = BspEnterCritical();
            sys->shot_bullet_count++;
            BspExitCritical(primask);
          }
          else if ((input.fire_burst_hold || vision_fire_freq > 0.0f) &&
                   (uint32_t)(now_ms - sys->last_burst_shot_ms) >=
                       auto_period_ms &&
                   fabsf(sys->dial_target_angle - dial_angle) <
                       0.5f * feed_step)
          {
            sys->dial_target_angle += feed_step;
            sys->last_burst_shot_ms = now_ms;
            sys->dial_shot_in_progress = true;
            primask = BspEnterCritical();
            sys->shot_bullet_count++;
            BspExitCritical(primask);
          }
        }
        if (scfg->single_fire_window_ms == 0U)
        {
          sys->single_fire_pending = false;
        }

        // 卡弹检测：位置偏差大 + 转速停滞 + 出力高，持续超时则退弹或达上限锁止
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
            sys->jam_retry_count++;
            sys->dial_shot_in_progress = false;
            sys->single_fire_pending = false;
            sys->jam_timer_active = false;
            if (scfg->jam_max_retries > 0U &&
                sys->jam_retry_count >= scfg->jam_max_retries)
            {
              sys->dial_jam_locked = true;
              sys->dial_state = kRobotDialIdle;
              sys->dial_target_angle = dial_angle;
            }
            else
            {
              sys->dial_state = kRobotDialUnjamming;
              sys->unjam_start_ms = now_ms;
              sys->dial_target_angle = dial_angle - scfg->unjam_reverse_angle;
            }
            MotionTrajectoryReset(&sys->dial_traj, sys->dial_target_angle,
                                  scfg->dial_shot_duration_s);
          }
        }
        else
        {
          sys->jam_timer_active = false;
        }
      }
      else
      {
        sys->single_fire_pending = false;
        sys->jam_timer_active = false;
        sys->dial_target_angle = dial_angle;
        MotionTrajectoryReset(&sys->dial_traj, sys->dial_target_angle,
                              scfg->dial_shot_duration_s);
      }
    }

    float dial_pos_ref = sys->dial_target_angle;
    float dial_vel_ff = 0.0f;
    if (scfg->dial_shot_duration_s > 0.0f)
    {
      sys->dial_traj.duration = scfg->dial_shot_duration_s;
      MotionTrajectoryUpdate(&sys->dial_traj, sys->dial_target_angle, dt);
      dial_pos_ref = sys->dial_traj.position;
      dial_vel_ff = sys->dial_traj.velocity;
    }

    dial_torque = ComputeCascadeTorque(
        &sys->dial_pos_pid, &sys->dial_vel_pid, dial_pos_ref, dial_angle,
        dial_omega, dial_vel_ff, 0.0f, dial_torque_limit);

    if (scfg->dial_powered_by_chassis)
    {
      // 拨弹盘接底盘 24V 口，优先级 Yaw > Dial > 4×M3508；使用电机自身轴速计算功耗
      float dial_shaft_omega = dial_snap.omega;
      float rail_total = (last_total_budget_w > 0.0f)
                             ? last_total_budget_w
                             : sys->tuning.chassis.fallback_power_limit;
      float yaw_p = (sys->tuning.gimbal.yaw_powered_by_chassis &&
                     isfinite(yaw_est_power_w) && yaw_est_power_w > 0.0f)
                        ? yaw_est_power_w
                        : 0.0f;
      float dial_rail_budget = fmaxf(0.0f, rail_total - yaw_p);
      float dial_alloc_torque = dial_torque;
      (void)PowerAllocate(&scfg->dial_power_model, &dial_torque,
                          &dial_shaft_omega, NULL, 1U, dial_rail_budget,
                          kPowerAllocProportional, &dial_alloc_torque);
      if (dial_alloc_torque != dial_torque)
      {
        if (sys->dial_vel_pid.is_antiwindup_enabled &&
            sys->dial_vel_pid.inv_dt > 0.0f)
        {
          PidTrackOutput(&sys->dial_vel_pid, dial_alloc_torque - dial_torque,
                         sys->dial_vel_pid.inv_dt);
        }
        dial_torque = dial_alloc_torque;
      }
      dial_est_power = PowerEstimateMotor(&scfg->dial_power_model, dial_torque,
                                          dial_shaft_omega);
    }
  }
  else
  {
    ResetCascadePid(&sys->dial_pos_pid, &sys->dial_vel_pid);
    MotionTrajectoryReset(&sys->dial_traj, dial_angle,
                          scfg->dial_shot_duration_s);
    sys->dial_target_inited = false;
    sys->jam_timer_active = false;
    sys->single_fire_pending = false;
    sys->dial_shot_in_progress = false;
  }

  primask = BspEnterCritical();
  sys->dial_est_power_w = dial_est_power;
  BspExitCritical(primask);

  sys->dial_torque_cmd = dial_torque;
  sys->friction_active = friction_active;
  sys->dial_active = true;
  sys->shoot_active = true;

  (void)ServiceDmMotor(sys, &sys->dial_motor, &sys->dial_tx,
                       (void *)sys->motor_map.shoot_dial.hfdcan, true,
                       clear_fault_req, false, 0.0f, dial_torque, now_ms);
}
