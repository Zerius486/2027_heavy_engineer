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
#include "alg_ladrc.h"
#include "alg_motion.h"
#include "alg_pid.h"
#include "alg_power.h"
#include "alg_quaternion.h"
#include "alg_td_nl.h"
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

// CAN 总线抽象发送接口（解耦 HAL FDCAN，实际总线句柄由 AppMotorConfig.hfdcan 指定）
typedef struct
{
  bool (*send_can)(void *bus, uint32_t std_id, const uint8_t data[8]);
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
  bool vision_aim_req;           // 视觉自瞄接管请求
  uint8_t vision_mode_req;       // 视觉工作模式请求（0: 空闲, 1: 自瞄）
} RobotInputCommand;

// 视觉下行指令纯数据快照（与 app_protocol.h 解耦，供主机测试复用）
typedef struct
{
  bool valid;
  uint8_t mode; // 0: 不控制, 1: 控制云台, 2: 控制云台并开火
  float yaw;
  float yaw_velocity;
  float yaw_acceleration;
  float pitch;
  float pitch_velocity;
  float pitch_acceleration;
  uint8_t fire_rate_hz;
} RobotVisionCommand;

// 视觉上行枪管世界姿态快照（供 app_protocol 上报 vernier）
typedef struct
{
  uint8_t mode;
  float q[4];
  float yaw;
  float yaw_velocity;
  float pitch;
  float pitch_velocity;
  float bullet_speed;
  uint16_t bullet_count;
} RobotVisionUplinkState;

// 底盘板载 BMI088 姿态快照（供云台 Yaw 跨线程世界系前馈/补偿及三维重力投影）
typedef struct
{
  bool valid;                   // IMU 在线且数据有效
  Quaternion chassis_quat;      // 世界系←底盘系单位四元数
  float chassis_yaw_continuous; // 底盘连续 Yaw 角（rad）
  float chassis_yaw_rate;       // 底盘 Z 轴角速度（rad/s，世界欧拉角速率）
  float chassis_roll;           // 底盘横滚角（rad）
  float chassis_pitch;          // 底盘俯仰角（rad）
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
  AppChassisConfig default_chassis_cfg;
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
  uint32_t prev_dt7_frame_count; // 上次解析时的 DBUS 有效帧计数（防重复帧漂移）
  bool has_dt7_frame_count;      // 帧计数初始化标志
  bool prev_wheel_clear_active;  // SW1下位拨轮清错边沿状态
  bool fire_armed;              // 上电/切模式时防 SW1 处于上位误发射
  bool fire_hold_timing;        // 长按连发计时激活标志
  uint32_t fire_hold_start_ms;  // 扳机按下起始时间戳（ms）
  RobotChassisMode kb_chassis_mode;
  bool kb_friction_on;
  uint32_t pending_pulses_seq;        // 边沿脉冲写入与消费同步状态
  bool latched_single_fire;
  bool latched_manual_unjam;
  uint32_t clear_fault_seq;           // 清错事件单调递增序号（多消费者广播）
  uint32_t gimbal_clear_fault_seen_seq;
  uint32_t shoot_clear_fault_seen_seq;

  // 4. 跨任务共享快照（通过临界区读写保护）
  RobotInputCommand input;
  RobotImuSnapshot imu;
  float imu_prev_yaw;
  double imu_continuous_yaw;
  bool imu_yaw_inited;
  float yaw_rel_angle; // 云台相对底盘 Yaw 角（rad，由编码器换算）
  bool yaw_rel_valid;  // Yaw 电机连续角是否已初始化
  bool chassis_power_on; // 裁判系统 0x0201 底盘 24V 供电状态
  bool gimbal_power_on;  // 裁判系统 0x0201 云台 24V 供电状态
  bool shoot_power_on;   // 裁判系统 0x0201 发射 24V 供电状态
  RobotVisionCommand vision_cmd;   // 最近一次视觉下行控制快照
  float vision_fire_freq_hz;       // 视觉协同建议射频（Hz，0 表示不自动开火）
  Quaternion barrel_world_quat;    // 枪管世界系姿态四元数（q_wc * q_yaw * q_pitch）
  float yaw_world_angle;           // 云台世界系 Yaw 角（rad）
  float yaw_world_omega;           // 云台世界系 Yaw 角速度（rad/s）
  float pitch_world_omega;         // 云台 Pitch 角速度（rad/s）
  float yaw_est_power_w;           // Yaw DM4310 本拍在底盘 24V 口的估算电功率（W）
  float dial_est_power_w;          // 拨弹盘 DM4310 本拍在底盘 24V 口的估算电功率（W）
  float last_chassis_omega_cmd;    // 底盘最近一次下发的旋转角速度指令（rad/s），供无 IMU 跟随虚拟世界系解耦
  float cached_bullet_speed;       // 最近有效 42mm 弹速（m/s）
  uint16_t shot_bullet_count;      // 累计拨弹计数

  // 5. 底盘控制状态
  Chassis kinetics;
  PidObject follow_pid;
  float ramp_vx_gimbal; // 云台系二维速度斜坡状态 vx（m/s）
  float ramp_vy_gimbal; // 云台系二维速度斜坡状态 vy（m/s）
  MotionRamp ramp_omega;
  PowerBudgetController power_budget;
  float last_power_budget_w;
  float last_wheels_power_budget_w;
  float last_chassis_est_power_w;
  float last_allocated_currents[kAppWheelCount];
  float chassis_max_temp_c;
  bool chassis_active;

  // 6. 云台控制状态
  PidObject yaw_pos_pid;
  PidObject yaw_vel_pid;
  PidObject pitch_pos_pid;
  PidObject pitch_vel_pid;
  LadrcObject yaw_vel_ladrc;
  LadrcObject pitch_vel_ladrc;
  GimbalFeedforward yaw_ff;
  GimbalFeedforward pitch_ff;
  TdNlObject yaw_td;
  TdNlObject pitch_td;
  float yaw_target;
  float pitch_target;
  float pitch_world_angle; // 经底盘 IMU 四元数投影的世界系枪管俯仰角（rad）
  float yaw_torque_cmd;
  float pitch_torque_cmd;
  float gimbal_max_temp_c;
  bool yaw_using_imu;
  bool vision_controlling;
  bool yaw_active;
  bool pitch_active;
  bool yaw_save_hw_zero_req; // 失能态下一次性发送 Yaw DM4310 0xFE 硬件零点请求
  bool yaw_target_inited;
  bool pitch_target_inited;
  bool gimbal_active;
  bool gimbal_targets_inited;

  // 7. 发射控制状态
  MotionRamp friction_ramp;
  float prev_friction_target_omega;
  bool friction_ready;
  PidObject dial_pos_pid;
  PidObject dial_vel_pid;
  MotionTrajectory dial_traj;
  float dial_target_angle;
  float dial_torque_cmd;
  bool dial_target_inited;
  bool single_fire_pending;        // 单发请求挂起标志（在有效期窗口内等待就绪）
  uint32_t single_fire_request_ms; // 单发请求时间戳（ms）
  bool dial_shot_in_progress;      // 当前正在完成一次拨弹步进
  uint8_t jam_retry_count;         // 连续自动退弹次数
  bool dial_jam_locked;            // 达重试上限后的卡弹锁止标志（手动 R 解除）
  uint32_t last_burst_shot_ms;
  RobotDialState dial_state;
  bool jam_timer_active;
  uint32_t jam_start_ms;
  uint32_t unjam_start_ms;
  float shoot_max_temp_c;
  bool friction_active;
  bool dial_active;
  bool shoot_active;
} RobotSystem;

#endif // APP_ROBOT_STATE_H
