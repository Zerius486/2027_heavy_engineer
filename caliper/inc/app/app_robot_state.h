/**
 * @file app_robot_state.h
 * @brief 2027 重装工程机器人（底盘 + 云台 + 发射）运行时状态定义
 */

#ifndef APP_ROBOT_STATE_H
#define APP_ROBOT_STATE_H

#include <stdbool.h>
#include <stdint.h>

#include "alg_feedforward.h"
#include "alg_kinetics.h"
#include "alg_motion.h"
#include "alg_pid.h"
#include "alg_power.h"
#include "app_config.h"
#include "dev_dji_motor.h"
#include "dev_dm_motor.h"

// 整车主模式
typedef enum
{
  kRobotModeSafe = 0,     // 安全停机（遥控器离线/SW2下位/急停）
  kRobotModeRc = 1,       // 遥控器模式（SW2中位）
  kRobotModeKeyMouse = 2, // 键鼠模式（SW2上位）
} RobotMasterMode;

// 底盘协调模式
typedef enum
{
  kRobotChassisDisabled = 0, // 底盘失能（无力/抱闸零电流）
  kRobotChassisFollow = 1,   // 底盘跟随云台 Yaw
  kRobotChassisSpin = 2,     // 小陀螺模式
  kRobotChassisSeparate = 3, // 云台底盘分离（底盘不跟随旋转）
} RobotChassisMode;

// 拨弹盘卡弹处理状态
typedef enum
{
  kRobotDialIdle = 0,      // 正常位置闭环
  kRobotDialUnjamming = 1, // 卡弹反转退弹中
} RobotDialState;

// CAN 总线抽象发送接口（解耦 HAL FDCAN，便于主机白盒测试注入）
typedef struct
{
  bool (*send_can)(void *bus, uint32_t std_id, const uint8_t data[8]);
  void *chassis_can; // 底盘 CAN（FDCAN1）
  void *gimbal_can;  // 云台 CAN（FDCAN2）
  void *shoot_can;   // 发射 CAN（FDCAN3）
} RobotBusTxOps;

// 输入解析结果快照（由遥控器/键鼠解析发布，各控制任务只读消费）
typedef struct
{
  RobotMasterMode master_mode;   // 整车主模式
  RobotChassisMode chassis_mode; // 底盘模式
  float vx_gimbal;               // 云台系期望前向速度（m/s）
  float vy_gimbal;               // 云台系期望左向速度（m/s）
  float yaw_delta;               // 本拍 Yaw 目标角度增量（rad）
  float pitch_delta;             // 本拍 Pitch 目标角度增量（rad）
  bool friction_enabled;         // 摩擦轮开启请求
  bool fire_single_pulse;        // 单发边沿脉冲（单步消费）
  bool fire_burst_hold;          // 长按连发状态
  bool manual_unjam_pulse;       // 手动退弹边沿脉冲
  bool clear_fault_pulse;        // 故障自愈清除脉冲
} RobotInputCommand;

// 底盘板载 BMI088 姿态快照（供云台 Yaw 跨线程世界系前馈/补偿）
typedef struct
{
  bool valid;                 // IMU 在线且数据有效
  float chassis_yaw_continuous; // 底盘连续 Yaw 角（rad）
  float chassis_yaw_rate;     // 底盘 Z 轴角速度（rad/s，已去零偏）
  float chassis_roll;         // 底盘横滚角（rad）
  float chassis_pitch;        // 底盘俯仰角（rad）
} RobotImuSnapshot;

// 达妙 DM4310 帧发送节奏追踪器（防 1kHz 刷屏使能/失能/清错帧）
typedef struct
{
  uint32_t last_probe_ms;
  uint32_t last_enable_ms;
  uint32_t last_disable_ms;
  uint32_t last_clear_err_ms;
  bool has_probe_tx;
  bool has_enable_tx;
  bool has_disable_tx;
  bool has_clear_tx;
  bool was_enabled;
} RobotDmTxTracker;

// 整车运行时总状态对象（纯调用方静态分配，严禁放入 FreeRTOS 任务栈）
typedef struct
{
  // 1. 静态配置与总线发送回调副本
  AppChassisConfig chassis_cfg;
  AppGimbalConfig gimbal_cfg;
  AppShootConfig shoot_cfg;
  AppRobotMotorMap motor_map;
  AppRobotTuningConfig tuning;
  RobotBusTxOps bus;
  bool initialized;

  // 2. 九台电机对象与达妙通信追踪
  DjiMotor chassis_motors[kAppWheelCount];
  DmMotor yaw_motor;
  DmMotor pitch_motor;
  DjiMotor friction_motors[kAppFrictionCount];
  DmMotor dial_motor;
  RobotDmTxTracker yaw_tx;
  RobotDmTxTracker pitch_tx;
  RobotDmTxTracker dial_tx;

  // 3. 输入解析状态与边沿记忆
  uint8_t prev_sw1;
  uint8_t prev_sw2;
  uint8_t prev_key_q;
  uint8_t prev_key_e;
  uint8_t prev_key_f;
  uint8_t prev_key_r;
  uint8_t prev_mouse_l;
  bool fire_armed;              // 上电/切模式时防 SW1 处于上位误发射
  bool fire_hold_timing;        // 长按连发计时激活标志
  uint32_t fire_hold_start_ms;  // 扳机按下起始时间戳（ms）
  RobotChassisMode kb_chassis_mode;
  bool kb_friction_on;
  uint32_t pending_pulses_seq;  // 边沿脉冲写入与消费同步状态
  bool latched_single_fire;
  bool latched_manual_unjam;
  bool latched_clear_fault;

  // 4. 跨任务共享快照（通过临界区读写保护）
  RobotInputCommand input;
  RobotImuSnapshot imu;
  float imu_prev_yaw;
  double imu_continuous_yaw;
  bool imu_yaw_inited;
  float yaw_rel_angle; // 云台相对底盘 Yaw 角（rad，由编码器换算）
  bool yaw_rel_valid;  // Yaw 电机连续角是否已初始化

  // 5. 底盘控制状态
  Chassis kinetics;
  PidObject follow_pid;
  MotionRamp ramp_vx;
  MotionRamp ramp_vy;
  MotionRamp ramp_omega;
  PowerBudgetController power_budget;
  float last_power_budget_w;
  float last_allocated_currents[kAppWheelCount];
  bool chassis_active;

  // 6. 云台控制状态
  PidObject yaw_pos_pid;
  PidObject yaw_vel_pid;
  PidObject pitch_pos_pid;
  PidObject pitch_vel_pid;
  GimbalFeedforward yaw_ff;
  GimbalFeedforward pitch_ff;
  float yaw_target;
  float pitch_target;
  float yaw_torque_cmd;
  float pitch_torque_cmd;
  bool yaw_using_imu;
  bool gimbal_active;
  bool gimbal_targets_inited;

  // 7. 发射控制状态
  MotionRamp friction_ramp;
  bool friction_ready;
  PidObject dial_pos_pid;
  PidObject dial_vel_pid;
  float dial_target_angle;
  float dial_torque_cmd;
  bool dial_target_inited;
  uint32_t last_burst_shot_ms;
  RobotDialState dial_state;
  bool jam_timer_active;
  uint32_t jam_start_ms;
  uint32_t unjam_start_ms;
  bool shoot_active;
} RobotSystem;

#endif // APP_ROBOT_STATE_H
