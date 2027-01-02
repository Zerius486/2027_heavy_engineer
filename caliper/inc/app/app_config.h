/**
 * @file app_config.h
 * @brief 机器人配置定义
 * @attention
 * 本文件与 app_robot.c、app_protocol.h/.c 平级，按机器人需求定义配置项。
 */

#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdbool.h>
#include <stdint.h>

#include "alg_feedforward.h"
#include "alg_gravity_comp.h"
#include "alg_kinetics.h"
#include "alg_pid.h"
#include "alg_power.h"
#include "dev_dji_motor.h"
#include "stm32h7xx_hal.h"

// 板卡角色枚举
typedef enum
{
  kAppBoardSingle = 0, // 单板控制
  kAppBoardGimbal,     // 双板云台端
  kAppBoardChassis,    // 双板底盘端
} AppBoardRole;

// 控制来源枚举
typedef enum
{
  kAppControlRemote = 0, // 遥控器
  kAppControlHost,       // 上位机
  kAppControlVision,     // 视觉
  kAppControlBoardLink,  // 板间通信
} AppControlSource;

// 机器人角色和默认控制来源配置结构体
typedef struct
{
  AppBoardRole board_role;         // 本板角色
  AppControlSource chassis_source; // 底盘默认控制来源
  AppControlSource gimbal_source;  // 云台默认控制来源
  AppControlSource shoot_source;   // 发射默认控制来源
} AppRobotConfig;

// 任务周期配置结构体
typedef struct
{
  uint32_t manager_period_ms; // 管理任务周期（ms）
  uint32_t gimbal_period_ms;  // 云台任务周期（ms）
  uint32_t chassis_period_ms; // 底盘任务周期（ms）
  uint32_t shoot_period_ms;   // 发射任务周期（ms）
} AppTaskConfig;

// 通信外设配置结构体
typedef struct
{
  UART_HandleTypeDef *remote_huart;       // 遥控器串口
  UART_HandleTypeDef *host_huart;         // 上位机串口
  UART_HandleTypeDef *vision_huart;       // 视觉串口
  UART_HandleTypeDef *referee_rx_huart;   // 裁判系统接收串口
  UART_HandleTypeDef *referee_tx_huart;   // 裁判系统发送串口
  FDCAN_HandleTypeDef *board_link_hfdcan; // 板间通信CAN
} AppCommunicationConfig;

// 电机映射和标定配置结构体
typedef struct
{
  FDCAN_HandleTypeDef *hfdcan; // 电机CAN
  uint32_t tx_id;              // 指令CAN ID，组帧电机填写组ID
  uint32_t rx_id;              // 反馈CAN ID
  float reduction_ratio;       // 电机转速与输出轴转速之比
  float zero_angle;            // 输出轴零位对应的电机角度（rad）
  float direction;             // 电机正向与机构正向的关系，取1或-1
} AppMotorConfig;

// 底盘机械配置结构体
typedef struct
{
  ChassisType type;     // 底盘类型
  ChassisParams params; // 底盘半轮距（m）
  float wheel_radius;   // 驱动轮半径（m）
  float max_speed;      // 底盘平移速度上限（m/s）
  float max_omega;      // 底盘旋转角速度上限（rad/s）
} AppChassisConfig;

// 云台配置结构体，角度相对机构零位
typedef struct
{
  float yaw_min;   // yaw最小角度（rad）
  float yaw_max;   // yaw最大角度（rad）
  float pitch_min; // pitch最小角度（rad）
  float pitch_max; // pitch最大角度（rad）
} AppGimbalConfig;

// 发射机构配置结构体
typedef struct
{
  float friction_omega; // 摩擦轮目标角速度（rad/s）
  float feed_angle;     // 拨弹盘单发转角（rad）
  float max_frequency;  // 最大发射频率（Hz）
} AppShootConfig;

// 底盘麦轮下标（轮序与 alg_kinetics.h 一致）
typedef enum
{
  kAppWheelLf = 0, // 左前
  kAppWheelLb = 1, // 左后
  kAppWheelRb = 2, // 右后
  kAppWheelRf = 3, // 右前
  kAppWheelCount = 4,
} AppWheelIndex;

// 摩擦轮下标
typedef enum
{
  kAppFrictionLeft = 0,  // 左摩擦轮
  kAppFrictionRight = 1, // 右摩擦轮
  kAppFrictionCount = 2,
} AppFrictionIndex;

// 整车电机映射与机械标定总配置
typedef struct
{
  AppMotorConfig chassis[kAppWheelCount];           // 底盘4×M3508
  AppMotorConfig gimbal_yaw;                        // 云台Yaw DM4310
  AppMotorConfig gimbal_pitch;                      // 云台Pitch DM4310
  AppMotorConfig shoot_friction[kAppFrictionCount]; // 发射2×无减速箱M3508
  AppMotorConfig shoot_dial;                        // 拨弹盘DM4310
} AppRobotMotorMap;

// 底盘控制与功率限制配置
typedef struct
{
  DjiMotorLadrcConfig wheel_ladrc;     // 麦轮速度环 1 阶 LADRC 参数
  PidConfig follow_pid;                // 云台跟随旋转角速度 PID（rad -> rad/s）
  float vx_rise_rate;                  // 前向加速斜坡上限（m/s^2）
  float vx_fall_rate;                  // 前向减速斜坡上限（m/s^2）
  float vy_rise_rate;                  // 横向加速斜坡上限（m/s^2）
  float vy_fall_rate;                  // 横向减速斜坡上限（m/s^2）
  float omega_rise_rate;               // 旋转角加速斜坡上限（rad/s^2）
  float omega_fall_rate;               // 旋转角减速斜坡上限（rad/s^2）
  float spin_omega;                    // 小陀螺角速度目标（rad/s）
  float spin_phase_lead_s;             // 小陀螺速度旋转相位超前时间常数（s）
  float max_wheel_rotor_omega;         // 单轮转子角速度限幅（rad/s）
  float motor_temp_warn_c;             // 底盘电机开始线性降额温度（℃）
  float motor_temp_max_c;              // 底盘电机热保护截断温度（℃）
  PowerMotorModel motor_power_model;   // M3508 转子侧四参数功率模型
  PowerBudgetConfig power_budget;      // 裁判缓冲能量预算配置
  float fallback_power_limit;          // 裁判系统离线时底盘兜底功率上限（W）
  float fallback_buffer_energy;        // 裁判系统离线时等效缓冲能量（J）
} AppChassisControlConfig;

// 云台控制、重力前馈与 DM4310 状态机节奏配置
typedef struct
{
  PidConfig yaw_pos_pid;          // Yaw 位置外环 PID（rad -> rad/s）
  PidConfig yaw_vel_pid;          // Yaw 速度内环 PID（rad/s -> Nm）
  bool use_ladrc_vel_loop;        // 是否启用云台速度内环 1 阶 LADRC
  DjiMotorLadrcConfig yaw_vel_ladrc;   // Yaw 速度内环 1 阶 LADRC 参数
  GimbalFeedforwardConfig yaw_ff; // Yaw 双级前馈配置
  float yaw_td_r;                 // Yaw 目标跟踪微分器加速度上限（rad/s^2，<=0 关闭）
  float yaw_td_h;                 // Yaw 目标跟踪微分器滤波时间（s，<=0 关闭）
  float yaw_torque_max;           // Yaw MIT 输出力矩限幅（Nm）
  float yaw_mit_kd;               // Yaw DM4310 本地 20 kHz 黏性阻尼 kd（Nms/rad，<=0 为纯力矩）
  bool use_imu_yaw_comp;          // 是否启用底盘 IMU 世界系 Yaw 补偿
  bool yaw_powered_by_chassis;    // Yaw DM4310 是否接在裁判底盘 24V 供电口
  PowerMotorModel yaw_power_model;// Yaw 输出轴力矩域四参数功率模型（u=Nm, omega=rad/s）

  PidConfig pitch_pos_pid;          // Pitch 位置外环 PID（rad -> rad/s）
  PidConfig pitch_vel_pid;          // Pitch 速度内环 PID（rad/s -> Nm）
  DjiMotorLadrcConfig pitch_vel_ladrc; // Pitch 速度内环 1 阶 LADRC 参数
  GimbalFeedforwardConfig pitch_ff; // Pitch 双级前馈配置（含重力补偿）
  GravityCompConfig pitch_gravity_comp; // Pitch 重力与 TF10 弹簧连杆补偿配置
  float pitch_td_r;                 // Pitch 目标跟踪微分器加速度上限（rad/s^2，<=0 关闭）
  float pitch_td_h;                 // Pitch 目标跟踪微分器滤波时间（s，<=0 关闭）
  float pitch_torque_max;           // Pitch MIT 输出力矩限幅（Nm）
  bool use_imu_pitch_gravity_comp;  // 是否启用底盘 IMU 三维四元数投影补偿 Pitch 重力前馈

  float dm_temp_warn_c;               // 达妙电机开始线性降额温度（℃）
  float dm_temp_max_c;                // 达妙电机热保护截断温度（℃）
  uint32_t dm_probe_period_ms;        // DM4310 离线/未初始化探测周期（ms）
  uint32_t dm_enable_retry_ms;        // DM4310 使能重试周期（ms）
  uint32_t dm_clear_err_retry_ms;     // DM4310 清错重试周期（ms）
  uint32_t dm_safe_disable_period_ms; // DM4310 失能保活周期（ms）
} AppGimbalControlConfig;

// 发射机构控制、卡弹反转与热量保护配置
typedef struct
{
  DjiMotorLadrcConfig friction_ladrc; // 无减速箱 M3508 速度环 LADRC 参数
  float friction_ramp_rise_rate;      // 摩擦轮升速斜坡（rad/s^2）
  float friction_ramp_fall_rate;      // 摩擦轮降速斜坡（rad/s^2）
  float friction_ready_tolerance;     // 摩擦轮就绪误差阈值（rad/s）
  float friction_min_fire_omega;      // 允许拨弹最低摩擦轮转速（rad/s）

  PidConfig dial_pos_pid;     // 拨弹盘位置外环 PID（rad -> rad/s）
  PidConfig dial_vel_pid;     // 拨弹盘速度内环 PID（rad/s -> Nm）
  float dial_torque_max;      // 拨弹盘 MIT 输出力矩限幅（Nm）
  float dial_shot_duration_s; // 拨弹盘单发五次轨迹时长（s，<=0 直接阶跃）
  bool dial_powered_by_chassis;   // 拨弹盘 DM4310 是否接在裁判底盘 24V 供电口
  PowerMotorModel dial_power_model;// 拨弹盘输出轴力矩域四参数功率模型（u=Nm, omega=rad/s）

  float jam_angle_err_rad;   // 卡弹判定角度误差阈值（rad）
  float jam_omega_thresh;    // 卡弹判定角速度上限（rad/s）
  float jam_torque_thresh;   // 卡弹判定力矩下限（Nm）
  uint32_t jam_detect_ms;    // 卡弹持续确认时长（ms）
  float unjam_reverse_angle; // 卡弹退弹回转角度（rad）
  uint32_t unjam_duration_ms;// 退弹动作持续时长（ms）
  uint32_t single_fire_window_ms; // 单发请求挂起有效期（ms）
  uint8_t jam_max_retries;        // 连续自动退弹最大重试次数（超限锁止待手动 R 解除）
  float friction_temp_warn_c;     // 摩擦轮开始线性降额温度（℃）
  float friction_temp_max_c;      // 摩擦轮热保护截断温度（℃）
  float dial_temp_warn_c;         // 拨弹盘开始线性降额温度（℃）
  float dial_temp_max_c;          // 拨弹盘热保护截断温度（℃）

  bool is_42mm_shooter;           // false: 17mm 热量口; true: 42mm 热量口
  uint16_t heat_margin;           // 发弹前预留热量裕量
  bool allow_fire_without_referee;// 裁判系统离线时是否允许发弹（调试台架用）
} AppShootControlConfig;

// 遥控器与键鼠输入映射配置
typedef struct
{
  int16_t stick_deadband;      // 摇杆死区（原始通道计数）
  float stick_full_scale;      // 摇杆满量程（660.0f）
  float rc_yaw_rate_max;       // 遥控器 Yaw 最大角速度（rad/s）
  float rc_pitch_rate_max;     // 遥控器 Pitch 最大角速度（rad/s）
  float mouse_yaw_sens;        // 鼠标 X 灵敏度（rad/count）
  float mouse_pitch_sens;      // 鼠标 Y 灵敏度（rad/count）
  float mouse_pitch_dir;       // 鼠标 Pitch 方向（+1 或 -1）
  float mouse_precision_scale; // 右键精细瞄准倍率
  float kb_normal_speed_scale; // 键盘常规移动速度倍率
  float kb_boost_speed_scale;  // Shift 加速倍率
  float kb_slow_speed_scale;   // Ctrl 慢速倍率
  uint32_t burst_hold_ms;      // 长按触发连发的判定时间（ms）
  int16_t wheel_spin_threshold;// 遥控器拨轮触发小陀螺阈值
  bool enable_keymouse;        // 是否启用 SW2 上位键鼠模式（false 时 SW2 上位作为 DT7 云台底盘分离模式）
  bool enable_spin;            // 是否允许小陀螺模式（存在 Yaw 软限位时强制禁止以防绕线）
} AppInputConfig;

// IMU 杆臂补偿、安装修正与热管理配置
typedef struct
{
  float lever_arm[3];                // 机体系 IMU 指向质心的杆臂向量（m），全零关闭
  float lever_arm_diff_lpf;          // 杆臂角加速度微分低通时间常数（s）
  bool use_install_matrix;           // 是否启用自定义 3×3 安装修正矩阵
  float install_matrix[9];           // 传感器到机体系安装修正矩阵（行优先）
  uint16_t temp_read_divider;        // 温度读取降频系数（默认 50 -> 20 Hz）
  uint32_t heater_warmup_timeout_ms; // 恒温预热等待上限（ms，0=非阻塞后台加热）
  float heater_warmup_tolerance_c;   // 恒温就绪容差（℃）
  bool enable_zupt;                  // 是否启用 ESKF 保守静止 ZUPT 零偏修正
} AppImuConfig;

// 视觉自瞄仲裁、弹速兜底与前馈限幅配置
typedef struct
{
  bool enabled;               // 是否允许视觉自瞄接管
  bool allow_auto_fire;       // 是否允许视觉 mode==2 协同触发拨弹（仍受热量/就绪硬门控）
  float default_bullet_speed; // 42mm 标称默认弹速（m/s，首弹前兜底）
  float max_extrapolate_s;    // 视觉指令 200Hz->1kHz 帧间外推上限（s）
  uint32_t tx_period_ms;      // 上行视觉状态发送周期（ms）
  float max_yaw_accel_ff;     // 视觉 Yaw 加速度前馈限幅（rad/s^2）
  float max_pitch_accel_ff;   // 视觉 Pitch 加速度前馈限幅（rad/s^2）
} AppVisionControlConfig;

// 整车控制调参总配置
typedef struct
{
  AppChassisControlConfig chassis;
  AppGimbalControlConfig gimbal;
  AppShootControlConfig shoot;
  AppInputConfig input;
  AppImuConfig imu;
  AppVisionControlConfig vision;
} AppRobotTuningConfig;

extern const AppRobotConfig g_app_robot_config;
extern const AppTaskConfig g_app_task_config;
extern const AppCommunicationConfig g_app_communication_config;

extern const AppChassisConfig g_app_chassis_config;
extern const AppGimbalConfig g_app_gimbal_config;
extern const AppShootConfig g_app_shoot_config;
extern const AppRobotMotorMap g_app_motor_map;
extern const AppRobotTuningConfig g_app_tuning_config;

void AppConfigInit(void);

#endif // APP_CONFIG_H
