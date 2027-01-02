/**
 * @file app_debug.h
 * @brief 面向 seria 工作台的双向调试遥测与在线调参协议（UART7 / 115200 bps）
 * @note 上行采用 seria Custom Struct（帧头 AA 55 + 28 路小端通道 + CRC16-Modbus LE），
 *       下行兼容 seria HEX 滑块/快捷指令与 E-STOP 模板（AA 55 + cmd + param_id + f32 LE + CRC16-Modbus LE）。
 */

#ifndef APP_DEBUG_H
#define APP_DEBUG_H

#include <stdbool.h>
#include <stdint.h>

#include "app_config.h"
#include "app_referee.h"
#include "app_robot_state.h"
#include "dev_bmi088.h"
#include "dev_dji_dt7.h"
#include "stm32h7xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

enum
{
  kDebugProtocolBaudrate = 115200U,
  kDebugDefaultTxPeriodMs = 20U, // 默认 50 Hz 遥测频率
  kDebugMinTxPeriodMs = 2U,
  kDebugMaxTxPeriodMs = 1000U,
  kDebugFrameHead0 = 0xAAU,
  kDebugFrameHead1 = 0x55U,
};

// CH1 status_bits 16 位状态位定义（对齐 seria StatGauge LED）
typedef enum
{
  kDebugStatusActive = (1U << 0),       // 整车任意控制机构处于使能态
  kDebugStatusEstop = (1U << 1),        // 全局急停锁存
  kDebugStatusRcOk = (1U << 2),         // 遥控器在线
  kDebugStatusRefOk = (1U << 3),        // 裁判系统在线
  kDebugStatusImuOk = (1U << 4),        // BMI088 有效
  kDebugStatusYawOk = (1U << 5),        // Yaw DM4310 就绪
  kDebugStatusPitchOk = (1U << 6),      // Pitch DM4310 就绪
  kDebugStatusDialOk = (1U << 7),       // 拨弹盘 DM4310 就绪
  kDebugStatusChassisOk = (1U << 8),    // 底盘 4×M3508 全部就绪
  kDebugStatusFricOk = (1U << 9),       // 摩擦轮 2×M3508 全部就绪
  kDebugStatusFricRdy = (1U << 10),     // 摩擦轮转速就绪
  kDebugStatusDialJam = (1U << 11),     // 拨弹盘卡弹锁止或反转退弹中
  kDebugStatusPwrChassis = (1U << 12),  // 裁判底盘 24V 输出使能
  kDebugStatusPwrGimbal = (1U << 13),   // 裁判云台 24V 输出使能
  kDebugStatusPwrShoot = (1U << 14),    // 裁判发射 24V 输出使能
  kDebugStatusThermalWarn = (1U << 15), // 任一电机温度达到降额告警阈值
} DebugStatusBit;

// 下行指令类型
typedef enum
{
  kDebugCmdSetParam = 0x01U, // 在线设置浮点控制参数
  kDebugCmdAction = 0x02U,   // 执行一次性控制动作
} DebugCmdType;

// kDebugCmdSetParam 对应的参数 ID
typedef enum
{
  kDebugParamYawPosKp = 0x01U,
  kDebugParamYawVelKp = 0x02U,
  kDebugParamYawVelKi = 0x03U,
  kDebugParamYawTdR = 0x04U,
  kDebugParamYawTdH = 0x05U,
  kDebugParamPitchPosKp = 0x06U,
  kDebugParamPitchVelKp = 0x07U,
  kDebugParamPitchVelKi = 0x08U,
  kDebugParamPitchKgGravity = 0x09U,
  kDebugParamPitchGravityZero = 0x0AU,
  kDebugParamPitchTdR = 0x0BU,
  kDebugParamChassisOmega0 = 0x0CU,
  kDebugParamChassisOmegaC = 0x0DU,
  kDebugParamChassisB0 = 0x0EU,
  kDebugParamFollowKp = 0x0FU,
  kDebugParamSpinOmega = 0x10U,
  kDebugParamFricOmega0 = 0x11U,
  kDebugParamFricOmegaC = 0x12U,
  kDebugParamFricB0 = 0x13U,
  kDebugParamTxPeriodMs = 0x14U,
  kDebugParamYawVelOmega0 = 0x15U,
  kDebugParamYawVelOmegaC = 0x16U,
  kDebugParamYawVelB0 = 0x17U,
  kDebugParamPitchVelOmega0 = 0x18U,
  kDebugParamPitchVelOmegaC = 0x19U,
  kDebugParamPitchVelB0 = 0x1AU,
  kDebugParamExciteAmp = 0x1BU,
  kDebugParamPitchKaAcc = 0x1CU,
  kDebugParamYawMitKd = 0x1DU,
  kDebugParamYawTorqueMax = 0x1EU,
  kDebugParamChassisMaxSpeed = 0x1FU,
  kDebugParamChassisMaxOmega = 0x20U,
  kDebugParamFollowKd = 0x21U,
} DebugParamId;

// kDebugCmdAction 对应的动作 ID
typedef enum
{
  kDebugActionEstop = 0x01U,          // 触发全局急停锁存
  kDebugActionClearEstop = 0x02U,     // 解除全局急停锁存
  kDebugActionClearFault = 0x03U,     // 广播故障自愈清错脉冲
  kDebugActionResetTuning = 0x04U,    // 恢复默认调参配置
  kDebugActionStepYaw = 0x05U,        // 台架安全门控 Yaw 交替阶跃激励
  kDebugActionStepPitch = 0x06U,      // 台架安全门控 Pitch 交替阶跃激励
  kDebugActionCancelStep = 0x07U,     // 取消激励并重锚定当前角度
  kDebugActionSaveYawHwZero = 0x08U,  // 失能态保存 Yaw DM4310 硬件零点 (0xFE)
} DebugActionId;

#pragma pack(push, 1)

// 上行遥测帧（总长 114 字节：2B 帧头 + 110B 载荷 + 2B CRC16-Modbus LE）
typedef struct
{
  uint8_t head[2];         // 固定为 {0xAA, 0x55}
  uint32_t t_ms;           // CH0: 硬件毫秒时间戳 (ms)
  uint16_t status_bits;    // CH1: 16 位状态位域
  float yaw_ref;           // CH2: Yaw 位置目标 (rad)
  float yaw_fb;            // CH3: Yaw 位置反馈 (rad)
  float yaw_omega;         // CH4: Yaw 角速度反馈 (rad/s)
  float yaw_torque;        // CH5: Yaw MIT 力矩指令 (Nm)
  float pitch_ref;         // CH6: Pitch 位置目标 (rad)
  float pitch_fb;          // CH7: Pitch 位置反馈 (rad)
  float pitch_omega;       // CH8: Pitch 角速度反馈 (rad/s)
  float pitch_torque;      // CH9: Pitch MIT 力矩指令 (Nm)
  float imu_roll;          // CH10: 底盘 IMU Roll (rad)
  float imu_pitch;         // CH11: 底盘 IMU Pitch (rad)
  float imu_yaw;           // CH12: 底盘 IMU 连续 Yaw (rad)
  float imu_temp;          // CH13: BMI088 温度 (degC)
  float vx_cmd;            // CH14: 底盘系 X 期望速度 (m/s)
  float vy_cmd;            // CH15: 底盘系 Y 期望速度 (m/s)
  float omega_cmd;         // CH16: 底盘期望角速度 (rad/s)
  float power_budget;      // CH17: 功率预算上限 (W)
  float chassis_cur_sum;   // CH18: 四轮分配电流绝对值之和 (A)
  float fric_ref;          // CH19: 摩擦轮斜坡目标角速度 (rad/s)
  float fric_l_omega;      // CH20: 左摩擦轮角速度 (rad/s)
  float fric_r_omega;      // CH21: 右摩擦轮角速度 (rad/s)
  float dial_torque;       // CH22: 拨弹盘 MIT 力矩指令 (Nm)
  float max_temp;          // CH23: 全车电机最高温度 (degC)
  float chassis_est_power; // CH24: 底盘 24V 总估算功率（四轮 + Yaw，W）
  float yaw_est_power;     // CH25: Yaw DM4310 估算功率 (W)
  float ref_buffer_j;      // CH26: 裁判系统缓冲能量 (J)
  float dial_est_power;    // CH27: 拨弹盘 DM4310 估算功率 (W)
  uint16_t crc16;          // CRC16-Modbus（小端，覆盖前 112 字节）
} DebugTelemetryFrame;

// 下行调参/控制指令帧（总长 10 字节：2B 帧头 + 6B 载荷 + 2B CRC16-Modbus LE）
typedef struct
{
  uint8_t head[2];  // 固定为 {0xAA, 0x55}
  uint8_t cmd;      // DebugCmdType
  uint8_t param_id; // DebugParamId 或 DebugActionId
  float value;      // 参数值（LE f32；动作指令忽略）
  uint16_t crc16;   // CRC16-Modbus（小端，覆盖前 8 字节）
} DebugRxCommand;

#pragma pack(pop)

// 调试协议链路统计信息
typedef struct
{
  uint32_t tx_frame_count;
  uint32_t tx_drop_count;
  uint32_t rx_frame_count;
  uint32_t rx_crc_error_count;
  uint32_t rx_invalid_count;
  uint32_t rx_queue_overflow_count;
  uint32_t applied_param_count;
  uint32_t applied_action_count;
} DebugProtocolStats;

uint16_t DebugCrc16Modbus(const uint8_t *data, uint16_t len);
bool DebugProtocolInit(UART_HandleTypeDef *huart,
                       const AppRobotTuningConfig *default_tuning);
void DebugProtocolRxCallback(uint8_t *rx_buffer, uint16_t rx_length);
uint32_t DebugProtocolProcessRx(RobotSystem *sys);
bool DebugProtocolBuildFrame(const RobotSystem *sys, const Bmi088Object *imu,
                             const Dt7Object *dt7,
                             const RefereeObject *referee, uint32_t now_ms,
                             DebugTelemetryFrame *out);
bool DebugProtocolStepTx(const RobotSystem *sys, const Bmi088Object *imu,
                         const Dt7Object *dt7, const RefereeObject *referee,
                         uint32_t now_ms);
uint32_t DebugProtocolGetTxPeriodMs(void);
float DebugProtocolGetExciteAmp(void);
void DebugProtocolGetStats(DebugProtocolStats *out);

#ifdef __cplusplus
}
#endif

#endif // APP_DEBUG_H
