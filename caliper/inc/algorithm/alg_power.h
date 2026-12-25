#ifndef ALG_POWER_H
#define ALG_POWER_H

#include <stdbool.h>
#include <stdint.h>

#define POWER_MAX_MOTORS 8U

// 功率分配策略
typedef enum
{
  kPowerAllocProportional = 0, // 解析等比例缩减（全向/麦轮保合外力方向）
  kPowerAllocKktWeighted = 1   // KKT 闭式加权分配（舵轮转向优先/抗打滑）
} PowerAllocStrategy;

// 单电机四项式功率模型：P = k_cu*u^2 + k_t*omega*u + k_iron*omega^2 + idle_loss
// 输入量 u 可为电流域（A，如 M3508）或输出轴力矩域（Nm，如 DM4310）
typedef struct
{
  float copper_loss;     // 铜损系数 k_cu（W/A^2 或 W/(Nm)^2）
  float torque_constant; // 转矩/反电动势系数 k_t（W/(rad/s·A) 或 W/(rad/s·Nm)）
  float iron_loss;       // 铁损/机械阻尼系数 k_iron（W/(rad/s)^2）
  float idle_loss;       // 静态待机损耗 P0（W）
} PowerMotorModel;

// 能量预算控制器配置（纯裁判系统缓冲能量闭环）
typedef struct
{
  float referee_buffer_target; // 裁判系统缓冲能量目标工作点（J，默认 40J）
  float referee_buffer_danger; // 裁判系统缓冲能量危险线（J，默认 15J）
  float referee_buffer_kp;     // 缓冲能量比例增益（W/J，默认 2.0）
  float min_power_ratio;       // 最低保底功率占裁判上限比例（默认 0.70）
} PowerBudgetConfig;

// 能量预算控制器运行时状态
typedef struct
{
  PowerBudgetConfig config;
  float power_budget; // 本拍允许的底盘总电功率上限（W）
  bool initialized;
} PowerBudgetController;

void PowerBudgetConfigInit(PowerBudgetConfig *config);
bool PowerBudgetInit(PowerBudgetController *ctrl,
                     const PowerBudgetConfig *config);
void PowerBudgetReset(PowerBudgetController *ctrl);
float PowerBudgetUpdate(PowerBudgetController *ctrl, float referee_power_limit,
                        float referee_buffer_energy);

float PowerEstimateMotor(const PowerMotorModel *model, float current,
                         float omega);
float PowerEstimateTotal(const PowerMotorModel *models, const float *currents,
                         const float *omegas, uint8_t count);
float PowerAllocate(const PowerMotorModel *models, const float *desired_currents,
                    const float *omegas, const float *weights, uint8_t count,
                    float budget, PowerAllocStrategy strategy,
                    float *allocated_currents);

#endif // ALG_POWER_H
