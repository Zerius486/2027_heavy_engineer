#include "alg_power.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "alg_conversion.h"

/**
 * @brief 使用纯裁判系统缓冲能量闭环的保守默认值初始化预算配置
 * @param config 配置结构体指针
 */
void PowerBudgetConfigInit(PowerBudgetConfig *config)
{
  if (config == NULL)
  {
    return;
  }
  config->referee_buffer_target = 40.0f;
  config->referee_buffer_danger = 15.0f;
  config->referee_buffer_kp = 2.0f;
  config->min_power_ratio = 0.70f;
}

/**
 * @brief 初始化能量预算控制器
 * @param ctrl 控制器指针
 * @param config 配置指针
 * @return true 表示成功
 */
bool PowerBudgetInit(PowerBudgetController *ctrl,
                     const PowerBudgetConfig *config)
{
  if (ctrl == NULL || config == NULL ||
      !isfinite(config->referee_buffer_target) ||
      !isfinite(config->referee_buffer_danger) ||
      !isfinite(config->referee_buffer_kp) ||
      !isfinite(config->min_power_ratio) ||
      config->referee_buffer_target < config->referee_buffer_danger ||
      config->referee_buffer_kp < 0.0f || config->min_power_ratio <= 0.0f ||
      config->min_power_ratio > 1.0f)
  {
    return false;
  }

  memset(ctrl, 0, sizeof(*ctrl));
  ctrl->config = *config;
  ctrl->initialized = true;
  return true;
}

/**
 * @brief 复位能量预算控制器状态
 * @param ctrl 控制器指针
 */
void PowerBudgetReset(PowerBudgetController *ctrl)
{
  if (ctrl == NULL)
  {
    return;
  }
  ctrl->power_budget = 0.0f;
}

/**
 * @brief 根据裁判系统上限与缓冲能量计算本拍功率预算
 * @param ctrl 控制器指针
 * @param referee_power_limit 裁判系统底盘功率上限（W）
 * @param referee_buffer_energy 裁判系统当前缓冲能量（J）
 * @return 本拍允许的底盘总电功率预算（W）
 */
float PowerBudgetUpdate(PowerBudgetController *ctrl, float referee_power_limit,
                        float referee_buffer_energy)
{
  if (ctrl == NULL || !ctrl->initialized || !isfinite(referee_power_limit) ||
      referee_power_limit <= 0.0f)
  {
    return 0.0f;
  }

  const PowerBudgetConfig *c = &ctrl->config;
  float safe_buffer = isfinite(referee_buffer_energy)
                          ? MathClamp(referee_buffer_energy, 0.0f, 250.0f)
                          : 0.0f;
  float min_power = referee_power_limit * c->min_power_ratio;

  // 裁判系统缓冲能量闭环预算（连续单调，低缓冲平滑降额至 min_power）
  float buffer_budget =
      referee_power_limit +
      c->referee_buffer_kp * (safe_buffer - c->referee_buffer_target);
  float max_referee_budget =
      referee_power_limit + fmaxf(0.0f, safe_buffer - c->referee_buffer_danger);
  buffer_budget = MathClamp(buffer_budget, min_power, max_referee_budget);
  if (safe_buffer < c->referee_buffer_danger)
  {
    float danger_at_edge = fminf(
        MathClamp(referee_power_limit +
                      c->referee_buffer_kp *
                          (c->referee_buffer_danger - c->referee_buffer_target),
                  min_power, referee_power_limit),
        referee_power_limit * 0.85f);
    float danger_ratio =
        MathClamp(safe_buffer / fmaxf(c->referee_buffer_danger, 1.0f), 0.0f,
                  1.0f);
    float danger_cap = min_power + (danger_at_edge - min_power) * danger_ratio;
    buffer_budget = fminf(buffer_budget, danger_cap);
  }

  ctrl->power_budget = buffer_budget;
  return ctrl->power_budget;
}

/**
 * @brief 计算单电机消耗电功率（非负截断，不将未验证的再生发电计入预算）
 * @param model 电机功率模型指针
 * @param current 电机电流（A）
 * @param omega 电机角速度（rad/s）
 * @return 消耗电功率（W）
 */
float PowerEstimateMotor(const PowerMotorModel *model, float current,
                         float omega)
{
  if (model == NULL || !isfinite(current) || !isfinite(omega))
  {
    return 0.0f;
  }
  float p = model->copper_loss * current * current +
            model->torque_constant * omega * current +
            model->iron_loss * omega * omega + model->idle_loss;
  return fmaxf(p, 0.0f);
}

/**
 * @brief 估算多电机底盘总消耗电功率
 * @param models 电机模型数组
 * @param currents 电流数组（A）
 * @param omegas 角速度数组（rad/s）
 * @param count 电机数量
 * @return 总消耗电功率（W）
 */
float PowerEstimateTotal(const PowerMotorModel *models, const float *currents,
                         const float *omegas, uint8_t count)
{
  if (models == NULL || currents == NULL || omegas == NULL ||
      count > POWER_MAX_MOTORS)
  {
    return 0.0f;
  }
  float total = 0.0f;
  for (uint8_t i = 0U; i < count; ++i)
  {
    total += PowerEstimateMotor(&models[i], currents[i], omegas[i]);
  }
  return total;
}

static float PowerSolveScaleQuadratic(float a, float b, float c)
{
  if (a > 1.0e-9f)
  {
    float disc = b * b - 4.0f * a * c;
    if (!(disc >= 0.0f))
    {
      return 0.0f;
    }
    float scale = (-b + sqrtf(disc)) / (2.0f * a);
    return MathClamp(scale, 0.0f, 1.0f);
  }
  if (b > 1.0e-9f)
  {
    return MathClamp(-c / b, 0.0f, 1.0f);
  }
  return (c <= 0.0f) ? 1.0f : 0.0f;
}

static float PowerSolveMotorCurrentForBudget(const PowerMotorModel *model,
                                             float desired_current, float omega,
                                             float allocated_power)
{
  if (PowerEstimateMotor(model, desired_current, omega) <= allocated_power)
  {
    return desired_current;
  }
  if (fabsf(desired_current) <= 1.0e-6f)
  {
    return 0.0f;
  }
  float a = model->copper_loss;
  float b = model->torque_constant * omega;
  float p_passive = model->iron_loss * omega * omega + model->idle_loss;
  float c = p_passive - allocated_power;

  if (a > 1.0e-9f)
  {
    float i_opt = -b / (2.0f * a);
    float disc = b * b - 4.0f * a * c;
    if (b * desired_current < 0.0f)
    {
      // 制动/发电象限：仅当 |desired_current| > |i_opt| 时向顶点 i_opt 收缩才能降低功耗
      if (fabsf(desired_current) <= fabsf(i_opt))
      {
        return desired_current;
      }
      if (!(disc >= 0.0f))
      {
        return i_opt;
      }
      float sqrt_disc = sqrtf(disc);
      if (desired_current >= 0.0f)
      {
        float root = (-b + sqrt_disc) / (2.0f * a);
        return MathClamp(root, i_opt, desired_current);
      }
      else
      {
        float root = (-b - sqrt_disc) / (2.0f * a);
        return MathClamp(root, desired_current, i_opt);
      }
    }

    if (allocated_power <= p_passive || !(disc >= 0.0f))
    {
      return 0.0f;
    }
    float sqrt_disc = sqrtf(disc);
    if (desired_current >= 0.0f)
    {
      float root = (-b + sqrt_disc) / (2.0f * a);
      return MathClamp(root, 0.0f, desired_current);
    }
    else
    {
      float root = (-b - sqrt_disc) / (2.0f * a);
      return MathClamp(root, desired_current, 0.0f);
    }
  }

  // 退化为线性情况
  if (b * desired_current < 0.0f)
  {
    return desired_current;
  }
  float rem_p = allocated_power - p_passive;
  if (rem_p <= 0.0f || fabsf(b) <= 1.0e-9f)
  {
    return 0.0f;
  }
  float max_i = rem_p / b;
  if (desired_current >= 0.0f)
  {
    return MathClamp(max_i, 0.0f, desired_current);
  }
  return MathClamp(max_i, desired_current, 0.0f);
}

static float PowerEvalScaledTotal(const float a[POWER_MAX_MOTORS],
                                    const float b[POWER_MAX_MOTORS],
                                    const float p_passive[POWER_MAX_MOTORS],
                                    uint8_t count, float scale)
{
  float total = 0.0f;
  for (uint8_t i = 0U; i < count; ++i)
  {
    float p = (a[i] * scale + b[i]) * scale + p_passive[i];
    if (p > 0.0f)
    {
      total += p;
    }
  }
  return total;
}

static float PowerBisectScale(const float a[POWER_MAX_MOTORS],
                              const float b[POWER_MAX_MOTORS],
                              const float p_passive[POWER_MAX_MOTORS],
                              uint8_t count, float budget, float lo, float hi)
{
  for (uint8_t iter = 0U; iter < 24U; ++iter)
  {
    float mid = 0.5f * (lo + hi);
    if (PowerEvalScaledTotal(a, b, p_passive, count, mid) <= budget)
    {
      lo = mid;
    }
    else
    {
      hi = mid;
    }
  }
  return lo;
}

/**
 * @brief 按功率预算执行解析等比例缩放或 KKT 闭式加权分配
 * @param models 电机功率模型数组
 * @param desired_currents 期望电流数组（A）
 * @param omegas 当前角速度数组（rad/s）
 * @param weights KKT 权重数组（仅 kPowerAllocKktWeighted 使用，传 NULL 默认全 1）
 * @param count 电机数量
 * @param budget 当前允许功率预算（W）
 * @param strategy 分配策略
 * @param allocated_currents 输出分配后电流数组（A）
 * @return 分配后预估总功率（W）
 */
float PowerAllocate(const PowerMotorModel *models, const float *desired_currents,
                    const float *omegas, const float *weights, uint8_t count,
                    float budget, PowerAllocStrategy strategy,
                    float *allocated_currents)
{
  if (models == NULL || desired_currents == NULL || omegas == NULL ||
      allocated_currents == NULL || count == 0U || count > POWER_MAX_MOTORS)
  {
    return 0.0f;
  }
  if (!isfinite(budget) || budget <= 0.0f)
  {
    memset(allocated_currents, 0, count * sizeof(float));
    return 0.0f;
  }

  float motor_p[POWER_MAX_MOTORS];
  float p_passive[POWER_MAX_MOTORS];
  float p_min[POWER_MAX_MOTORS];
  bool is_braking[POWER_MAX_MOTORS];
  float total_p = 0.0f;
  for (uint8_t i = 0U; i < count; ++i)
  {
    if (!isfinite(desired_currents[i]) || !isfinite(omegas[i]))
    {
      memset(allocated_currents, 0, count * sizeof(float));
      return 0.0f;
    }
    motor_p[i] = PowerEstimateMotor(&models[i], desired_currents[i], omegas[i]);
    p_passive[i] = fmaxf(
        models[i].iron_loss * omegas[i] * omegas[i] + models[i].idle_loss, 0.0f);
    float b = models[i].torque_constant * omegas[i];
    is_braking[i] = (b * desired_currents[i] < 0.0f);
    if (is_braking[i])
    {
      if (models[i].copper_loss > 1.0e-9f)
      {
        float i_opt = -b / (2.0f * models[i].copper_loss);
        p_min[i] = (fabsf(desired_currents[i]) <= fabsf(i_opt))
                       ? motor_p[i]
                       : PowerEstimateMotor(&models[i], i_opt, omegas[i]);
      }
      else
      {
        p_min[i] = motor_p[i];
      }
    }
    else
    {
      p_min[i] = fminf(motor_p[i], p_passive[i]);
    }
    total_p += motor_p[i];
    allocated_currents[i] = desired_currents[i];
  }

  if (total_p <= budget)
  {
    return total_p;
  }

  if (strategy == kPowerAllocKktWeighted)
  {
    // Active-Set KKT 水漫求解：保护高权重轴且不跨越电机不可削减功耗下限 p_min
    bool active[POWER_MAX_MOTORS];
    float p_alloc[POWER_MAX_MOTORS];
    for (uint8_t i = 0U; i < count; ++i)
    {
      active[i] = (motor_p[i] > p_min[i] + 1.0e-5f);
      p_alloc[i] = motor_p[i];
    }

    for (uint8_t iter = 0U; iter < count; ++iter)
    {
      float fixed_p = 0.0f;
      float active_p = 0.0f;
      float sum_inv_w = 0.0f;
      for (uint8_t i = 0U; i < count; ++i)
      {
        if (active[i])
        {
          float w =
              (weights != NULL && isfinite(weights[i]) && weights[i] > 1.0e-6f)
                  ? weights[i]
                  : 1.0f;
          active_p += motor_p[i];
          sum_inv_w += 1.0f / w;
        }
        else
        {
          fixed_p += p_alloc[i];
        }
      }

      if (sum_inv_w <= 0.0f)
      {
        break;
      }
      if (fixed_p >= budget)
      {
        for (uint8_t i = 0U; i < count; ++i)
        {
          if (active[i])
          {
            p_alloc[i] = p_min[i];
          }
        }
        break;
      }

      float lambda = (active_p + fixed_p - budget) / sum_inv_w;
      bool clipped = false;
      for (uint8_t i = 0U; i < count; ++i)
      {
        if (!active[i])
        {
          continue;
        }
        float w =
            (weights != NULL && isfinite(weights[i]) && weights[i] > 1.0e-6f)
                ? weights[i]
                : 1.0f;
        float trial = motor_p[i] - lambda / w;
        if (trial <= p_min[i] + 1.0e-6f)
        {
          p_alloc[i] = p_min[i];
          active[i] = false;
          clipped = true;
        }
      }
      if (!clipped)
      {
        for (uint8_t i = 0U; i < count; ++i)
        {
          if (active[i])
          {
            float w = (weights != NULL && isfinite(weights[i]) &&
                       weights[i] > 1.0e-6f)
                          ? weights[i]
                          : 1.0f;
            p_alloc[i] = motor_p[i] - lambda / w;
          }
        }
        break;
      }
    }

    for (uint8_t i = 0U; i < count; ++i)
    {
      allocated_currents[i] = PowerSolveMotorCurrentForBudget(
          &models[i], desired_currents[i], omegas[i], p_alloc[i]);
    }
    return PowerEstimateTotal(models, allocated_currents, omegas, count);
  }

  // 等比例缩减：纯驱动走 O(1) 解析二次求根；驱动+制动混象限利用截断总功率凸性统一缩放，严格保合外力方向
  bool any_braking = false;
  for (uint8_t i = 0U; i < count; ++i)
  {
    if (is_braking[i])
    {
      any_braking = true;
      break;
    }
  }

  if (!any_braking)
  {
    float fixed_p = 0.0f;
    float a = 0.0f;
    float b = 0.0f;
    float passive_scalable_sum = 0.0f;
    bool scalable[POWER_MAX_MOTORS];
    for (uint8_t i = 0U; i < count; ++i)
    {
      scalable[i] = (motor_p[i] > p_passive[i] + 1.0e-5f);
      if (scalable[i])
      {
        a += models[i].copper_loss * desired_currents[i] * desired_currents[i];
        b += models[i].torque_constant * omegas[i] * desired_currents[i];
        passive_scalable_sum += p_passive[i];
      }
      else
      {
        fixed_p += motor_p[i];
      }
    }
    float scale = PowerSolveScaleQuadratic(
        a, b, fixed_p + passive_scalable_sum - budget);
    for (uint8_t i = 0U; i < count; ++i)
    {
      if (scalable[i])
      {
        allocated_currents[i] = desired_currents[i] * scale;
      }
    }
    return PowerEstimateTotal(models, allocated_currents, omegas, count);
  }

  float a_arr[POWER_MAX_MOTORS];
  float b_arr[POWER_MAX_MOTORS];
  for (uint8_t i = 0U; i < count; ++i)
  {
    a_arr[i] = models[i].copper_loss * desired_currents[i] * desired_currents[i];
    b_arr[i] = models[i].torque_constant * omegas[i] * desired_currents[i];
  }

  float scale = 0.0f;
  float p0 = PowerEvalScaledTotal(a_arr, b_arr, p_passive, count, 0.0f);
  if (p0 <= budget)
  {
    scale = PowerBisectScale(a_arr, b_arr, p_passive, count, budget, 0.0f, 1.0f);
  }
  else
  {
    // 静态损耗已超预算时，先用黄金分割求凸总功率函数的最小点 s_min
    const float kInvPhi = 0.6180339887498949f;
    float lo = 0.0f;
    float hi = 1.0f;
    float x1 = hi - kInvPhi * (hi - lo);
    float x2 = lo + kInvPhi * (hi - lo);
    float f1 = PowerEvalScaledTotal(a_arr, b_arr, p_passive, count, x1);
    float f2 = PowerEvalScaledTotal(a_arr, b_arr, p_passive, count, x2);
    for (uint8_t iter = 0U; iter < 24U; ++iter)
    {
      if (f1 < f2)
      {
        hi = x2;
        x2 = x1;
        f2 = f1;
        x1 = hi - kInvPhi * (hi - lo);
        f1 = PowerEvalScaledTotal(a_arr, b_arr, p_passive, count, x1);
      }
      else
      {
        lo = x1;
        x1 = x2;
        f1 = f2;
        x2 = lo + kInvPhi * (hi - lo);
        f2 = PowerEvalScaledTotal(a_arr, b_arr, p_passive, count, x2);
      }
    }
    float s_min = (f1 <= f2) ? x1 : x2;
    float p_min_total = (f1 <= f2) ? f1 : f2;
    if (p_min_total <= budget)
    {
      scale = PowerBisectScale(a_arr, b_arr, p_passive, count, budget, s_min,
                               1.0f);
    }
    else
    {
      scale = s_min;
    }
  }

  for (uint8_t i = 0U; i < count; ++i)
  {
    allocated_currents[i] = desired_currents[i] * scale;
  }
  return PowerEstimateTotal(models, allocated_currents, omegas, count);
}
