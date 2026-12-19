/**
 * @file app_robot_ctrl.h
 * @brief 2027 重装工程机器人控制纯 C11 核心接口（无 HAL/板级头文件耦合）
 */

#ifndef APP_ROBOT_CTRL_H
#define APP_ROBOT_CTRL_H

#include <stdbool.h>
#include <stdint.h>

#include "app_referee.h"
#include "app_robot_state.h"
#include "dev_bmi088.h"
#include "dev_dji_dt7.h"

/**
 * @brief 初始化整车控制对象、9台电机、控制环路及外设守护登记
 * @param sys 整车状态对象指针（调用方静态分配）
 * @param chassis_cfg 底盘机械参数
 * @param gimbal_cfg 云台限位参数
 * @param shoot_cfg 发射机构参数
 * @param motor_map 电机 ID/方向/减速比映射表
 * @param tuning 控制律、前馈、功率限制与输入调参
 * @param bus CAN 发送适配器
 * @return true 初始化成功; false 参数非法
 */
bool RobotCtrlInit(RobotSystem *sys, const AppChassisConfig *chassis_cfg,
                   const AppGimbalConfig *gimbal_cfg,
                   const AppShootConfig *shoot_cfg,
                   const AppRobotMotorMap *motor_map,
                   const AppRobotTuningConfig *tuning,
                   const RobotBusTxOps *bus);

/**
 * @brief 底盘 FDCAN1 接收分发（4×M3508）
 */
void RobotCtrlOnChassisCanRx(RobotSystem *sys, uint32_t std_id,
                             uint8_t rx_data[8]);

/**
 * @brief 云台 FDCAN2 接收分发（Yaw + Pitch DM4310）
 */
void RobotCtrlOnGimbalCanRx(RobotSystem *sys, uint32_t std_id,
                            const uint8_t rx_data[8]);

/**
 * @brief 发射 FDCAN3 接收分发（2×无减速箱M3508 + 拨弹盘DM4310）
 */
void RobotCtrlOnShootCanRx(RobotSystem *sys, uint32_t std_id,
                           uint8_t rx_data[8]);

/**
 * @brief 从板载 BMI088 更新连续底盘 Yaw 与角速度快照
 */
void RobotCtrlUpdateImuSnapshot(RobotSystem *sys, const Bmi088Object *imu);

/**
 * @brief 解析 DT7 遥控器与键鼠输入并生成安全互锁的运动/火控指令
 */
void RobotCtrlParseInput(RobotSystem *sys, const Dt7Object *dt7, float dt,
                         uint32_t now_ms);

/**
 * @brief 管理任务单步：裁判系统解包 + 外设看门狗轮询 + 全局急停联锁
 */
void RobotCtrlStepManager(RobotSystem *sys, RefereeObject *referee,
                          uint32_t now_ms);

/**
 * @brief 云台任务单步：DM4310 串级 PID + Pitch 重力前馈 + MIT 纯力矩发送
 */
void RobotCtrlStepGimbal(RobotSystem *sys, float dt, uint32_t now_ms);

/**
 * @brief 底盘任务单步：云台系速度旋转 + 跟随/小陀螺 + 麦轮解算 + LADRC + 功率分配
 */
void RobotCtrlStepChassis(RobotSystem *sys, const RefereeObject *referee,
                          float dt, uint32_t now_ms);

/**
 * @brief 发射任务单步：摩擦轮 LADRC 闭环 + 热量/就绪互锁 + 拨弹盘位置环与抗卡弹
 */
void RobotCtrlStepShoot(RobotSystem *sys, const RefereeObject *referee,
                        float dt, uint32_t now_ms);

#endif // APP_ROBOT_CTRL_H
