/**
 * @file app_config.c
 * @brief 2027 重装工程机器人硬件映射、机构尺寸与控制调参配置
 * @attention
 * 本文件与 app_robot.c、app_protocol.h/.c 平级；实车标定前请在对应 TBD 处核对零位、方向与物理尺寸。
 */

#include "app_config.h"

#include <stddef.h>

#include "alg_conversion.h"
#include "app_debug.h"
#include "app_protocol.h"
#include "app_referee.h"
#include "board_config.h"
#include "bsp_uart.h"
#include "dev_dji_dt7.h"

// M3508 原装行星减速箱减速比 3591:187 ≈ 19.2032
#define APP_M3508_GEAR_RATIO (3591.0f / 187.0f)

void RobotAppHardwareInit(void);

const AppRobotConfig g_app_robot_config = {
    .board_role = kAppBoardSingle,
    .chassis_source = kAppControlRemote,
    .gimbal_source = kAppControlRemote,
    .shoot_source = kAppControlRemote,
};

const AppTaskConfig g_app_task_config = {
    .manager_period_ms = 10U,
    .gimbal_period_ms = 1U,
    .chassis_period_ms = 1U,
    .shoot_period_ms = 1U,
};

const AppCommunicationConfig g_app_communication_config = {
    .remote_huart = &huart5,      // DT7 DBUS (100 kbps 8E2)
    .host_huart = &huart7,        // seria 调试遥测与在线调参串口 (115200 bps)
    .vision_huart = &huart10,     // 预留自瞄串口
    .referee_rx_huart = &huart1,  // 裁判系统接收 (115200 bps)
    .referee_tx_huart = &huart1,  // 裁判系统发送 (115200 bps)
    .board_link_hfdcan = NULL,
};

// 底盘实测机械参数（前后轴距 400 mm、左右轮距 498 mm、麦轮直径 152.43 mm）
const AppChassisConfig g_app_chassis_config = {
    .type = kMecanumWheel,
    .params = {0.200f, 0.249f}, // lx=400/2 mm, ly=498/2 mm (m)
    .wheel_radius = 0.076215f,  // 麦轮半径 152.43/2 mm (m)
    .max_speed = 1.5f,        // 首次整车联调保守平移线速度上限 (m/s)
    .max_omega = 3.0f,        // 首次整车联调保守旋转角速度上限 (rad/s)
};

// 云台相对零位限位（已装滑环：Yaw 不设软件限位，yaw_min == yaw_max == 0.0f；
// Pitch 水平位置通过 0xFE 保存为硬件零点（zero_angle=0.0f），下盖板未装临时下限 -17.16°，装好复测后再放宽至约 -0.65f）
const AppGimbalConfig g_app_gimbal_config = {
    .yaw_min = 0.0f, // 已装滑环，Yaw 无限位
    .yaw_max = 0.0f, // 已装滑环，Yaw 无限位
    .pitch_min = -0.27f, // 当前实测下限 -0.2994 rad (-17.16°) 内缩 ~0.029 rad 安全余量
    .pitch_max = 1.13f,  // 当前实测上限 +1.1647 rad (+66.73°) 内缩 ~0.035 rad 安全余量
};

// 发射机构标称参数（42mm 口径：2×无减速箱 M3508 摩擦轮 + DM4310 拨弹盘）
const AppShootConfig g_app_shoot_config = {
    .friction_omega = 650.0f,                // 无减速箱 M3508 目标角速度 (rad/s, ~6200 RPM), TBD
    .feed_angle = (2.0f * (float)M_PI) / 7.0f, // 7 槽拨弹盘单发角度 (360/7 ° ≈ 51.43°, rad)
    .max_frequency = 12.0f,                  // 最大连发频率 (Hz)
};

// 整车 9 台电机 FDCAN 映射与安装方向（TBD：实车上电确认方向与零位偏置）
// - FDCAN1（底盘侧）：4×底盘 M3508（0x200 组发，0x201~0x204 反馈）+ 拨弹盘 DM4310（0x003/0x13）
// - FDCAN2（塔台下侧）：Yaw DM4310（0x001/0x11，已装滑环无限位，待标定正前方 zero_angle）
// - FDCAN3（经滑环至云台上部）：Pitch DM4310（0x002/0x12）+ 2×摩擦轮无减速箱 M3508（0x200/0x201~0x202）
const AppRobotMotorMap g_app_motor_map = {
    .chassis =
        {
            [kAppWheelLf] =
                {
                    .hfdcan = &hfdcan1,
                    .tx_id = 0x200U,
                    .rx_id = 0x201U,
                    .reduction_ratio = APP_M3508_GEAR_RATIO,
                    .zero_angle = 0.0f,
                    .direction = 1.0f,
                },
            [kAppWheelLb] =
                {
                    .hfdcan = &hfdcan1,
                    .tx_id = 0x200U,
                    .rx_id = 0x202U,
                    .reduction_ratio = APP_M3508_GEAR_RATIO,
                    .zero_angle = 0.0f,
                    .direction = 1.0f,
                },
            [kAppWheelRb] =
                {
                    .hfdcan = &hfdcan1,
                    .tx_id = 0x200U,
                    .rx_id = 0x203U,
                    .reduction_ratio = APP_M3508_GEAR_RATIO,
                    .zero_angle = 0.0f,
                    .direction = -1.0f,
                },
            [kAppWheelRf] =
                {
                    .hfdcan = &hfdcan1,
                    .tx_id = 0x200U,
                    .rx_id = 0x204U,
                    .reduction_ratio = APP_M3508_GEAR_RATIO,
                    .zero_angle = 0.0f,
                    .direction = -1.0f,
                },
        },
    .gimbal_yaw =
        {
            .hfdcan = &hfdcan2,
            .tx_id = 0x01U,
            .rx_id = 0x11U,
            .reduction_ratio = 1.0f,
            .zero_angle = 0.0f, // TBD：云台正前方对应 DM4310 角度
            .direction = 1.0f,
        },
    .gimbal_pitch =
        {
            .hfdcan = &hfdcan3, // 经滑环与摩擦轮共用 FDCAN3（MIT ID 0x002 不与 0x200 冲突）
            .tx_id = 0x02U,
            .rx_id = 0x12U,
            .reduction_ratio = 1.0f,
            .zero_angle = 0.0f, // 水平位置通过 0xFE 保存为硬件零点，确保 -0.27..+1.13 rad 远离 ±π 边界
            .direction = -1.0f,    // 抬头时 raw_rad 由 -2.5416 减至 -4.0057
        },
    .shoot_friction =
        {
            [kAppFrictionLeft] =
                {
                    .hfdcan = &hfdcan3,
                    .tx_id = 0x200U,
                    .rx_id = 0x202U, // 实测物理左轮为 C620 ID 2，向前出弹正转
                    .reduction_ratio = 1.0f, // 无减速箱 M3508，1:1 直驱
                    .zero_angle = 0.0f,
                    .direction = 1.0f,
                },
            [kAppFrictionRight] =
                {
                    .hfdcan = &hfdcan3,
                    .tx_id = 0x200U,
                    .rx_id = 0x201U, // 实测物理右轮为 C620 ID 1，向前出弹反转
                    .reduction_ratio = 1.0f, // 无减速箱 M3508，1:1 直驱
                    .zero_angle = 0.0f,
                    .direction = -1.0f,
                },
        },
    .shoot_dial =
        {
            .hfdcan = &hfdcan1, // 与底盘 4×M3508 共用 FDCAN1（MIT ID 0x003 不与 0x200 冲突）
            .tx_id = 0x03U,     // MIT 发送 ID = 0x003
            .rx_id = 0x13U,
            .reduction_ratio = 1.0f,
            .zero_angle = 0.0f,
            .direction = 1.0f,
        },
};

// 整车控制律与调参默认配置（TBD：按实车阶跃响应与辨识微调）
const AppRobotTuningConfig g_app_tuning_config = {
    .chassis =
        {
            .wheel_ladrc =
                {
                    .omega_0 = 80.0f,
                    .omega_c = 20.0f,
                    .b0 = 300.0f, // 兼顾架空(~600)与整机落地(~150)的保守初值，落地后按实测微调
                    .period_ms = 1U,
                },
            .follow_pid =
                {
                    .kp = 4.5f,
                    .ki = 0.0f,
                    .kd = 0.1f,
                    .sampling_time = 0.001f,
                    .inv_dt = 1000.0f,
                    .is_derivativeonfeedback_enabled = true,
                    .is_antiwindup_enabled = true,
                    .output_max = 6.0f,
                    .integral_max = 0.5f,
                    .is_deadband_enabled = true,
                    .deadband_threshold = 0.03f,
                },
            .vx_rise_rate = 8.0f,
            .vx_fall_rate = 12.0f,
            .vy_rise_rate = 8.0f,
            .vy_fall_rate = 12.0f,
            .omega_rise_rate = 15.0f,
            .omega_fall_rate = 20.0f,
            .spin_omega = 5.5f,
            .spin_phase_lead_s = 0.025f,
            .max_wheel_rotor_omega = 800.0f,
            .motor_temp_warn_c = 70.0f,
            .motor_temp_max_c = 85.0f,
            .motor_power_model =
                {
                    .copper_loss = 0.20f,
                    .torque_constant = 0.015622f,
                    .iron_loss = 1.5e-5f,
                    .idle_loss = 1.2f,
                },
            .power_budget =
                {
                    .mode = kPowerModeRefereeOnly,
                    .referee_buffer_target = 40.0f,
                    .referee_buffer_danger = 15.0f,
                    .referee_buffer_kp = 2.0f,
                    .min_power_ratio = 0.70f,
                },
            .fallback_power_limit = 400.0f, // 无裁判系统完整形态考核期间放宽兜底功率上限（裁判在线时以实际限值为准）
            .fallback_buffer_energy = 60.0f,
        },
    .gimbal =
        {
            .yaw_pos_pid =
                {
                    .kp = 12.0f,
                    .ki = 0.0f,
                    .kd = 0.0f,
                    .sampling_time = 0.001f,
                    .inv_dt = 1000.0f,
                    .is_derivativeonfeedback_enabled = true,
                    .is_antiwindup_enabled = true,
                    .output_max = 15.0f,
                    .integral_max = 1.0f,
                },
            .yaw_vel_pid =
                {
                    .kp = 0.55f, // 滑环带载实测推荐初值（抑制静摩擦爬行与过冲）
                    .ki = 0.8f,  // 提高积分响应以越过 ~0.40 Nm 静摩擦死区
                    .kd = 0.0f,
                    .sampling_time = 0.001f,
                    .inv_dt = 1000.0f,
                    .is_derivativeonfeedback_enabled = true,
                    .is_antiwindup_enabled = true,
                    .output_max = 3.5f,   // 滑环带载推荐限幅 3.5 Nm
                    .integral_max = 1.5f, // 同步收窄积分限幅
                },
            .use_ladrc_vel_loop = false, // 使用普通串级 PID（避免大惯量 LADRC b0=25 推裸电机抖动）
            .yaw_vel_ladrc =
                {
                    .omega_0 = 60.0f,
                    .omega_c = 15.0f,
                    .b0 = 25.0f,
                    .period_ms = 1U,
                },
            .yaw_ff =
                {
                    .enabled = true,
                    .enable_velocity_ff = true,
                    .enable_dynamic_ff = false,
                    .enable_gravity_ff = false,
                    .kv_vel = 0.9f,
                    .coulomb_smooth_omega = 0.1f,
                    .omega_ff_limit = 15.0f,
                    .output_ff_limit = 3.0f,
                    .lpf_cutoff_hz = 50.0f,
                },
            .yaw_td_r = 40.0f,
            .yaw_td_h = 0.015f,
            .yaw_torque_max = 3.5f, // 滑环带载推荐力矩限幅 3.5 Nm（与 yaw_vel_pid.output_max 一致）
            .yaw_mit_kd = 0.20f,    // DM4310 本地 20 kHz 阻尼 kd，主动抑制过冲
            .use_imu_yaw_comp = false, // 控制板非固连阶段禁用底盘 IMU Yaw 补偿，纯编码器控制防漂移
            .yaw_powered_by_chassis = true,
            // 基于实测 DM4310 参数（R=0.622411 Ω, λ=0.00439826 Wb, Pn=14, N=10, b=1.94087e-4）换算：
            // Kt_out = 1.5*Pn*λ*N ≈ 0.9236 Nm/A, k_cu_tau = 1.5*R/Kt_out^2 ≈ 1.094（含约 5% 线损/MOS 取 1.15）
            .yaw_power_model =
                {
                    .copper_loss = 1.15f,
                    .torque_constant = 1.0f,
                    .iron_loss = 0.025f,
                    .idle_loss = 1.5f,
                },
            .pitch_pos_pid =
                {
                    .kp = 21.5f, // 台架实测基准（配 vel_kp=1.25/vel_ki=2.0，1.15°阶跃 110ms 零超调）
                    .ki = 0.0f,
                    .kd = 0.0f,
                    .sampling_time = 0.001f,
                    .inv_dt = 1000.0f,
                    .is_derivativeonfeedback_enabled = true,
                    .is_antiwindup_enabled = true,
                    .output_max = 12.0f,
                    .integral_max = 1.0f,
                },
            .pitch_vel_pid =
                {
                    .kp = 1.25f, // 避开 >=1.6 时的 50Hz 锯齿区，保留充足相位裕度
                    .ki = 2.0f,
                    .kd = 0.0f,
                    .sampling_time = 0.001f,
                    .inv_dt = 1000.0f,
                    .is_derivativeonfeedback_enabled = true,
                    .is_antiwindup_enabled = true,
                    .output_max = 6.0f,
                    .integral_max = 3.0f,
                },
            .pitch_vel_ladrc =
                {
                    .omega_0 = 60.0f,
                    .omega_c = 14.0f,
                    .b0 = 25.0f,
                    .period_ms = 1U,
                },
            .pitch_ff =
                {
                    .enabled = true,
                    .enable_velocity_ff = true,
                    .enable_dynamic_ff = true,
                    .enable_gravity_ff = false, // 由 pitch_gravity_comp 统一计算重力与弹簧连杆，避免双算
                    .kv_vel = 0.85f,
                    .ka_acc = 0.035f,          // 保守约 60% CAD 估算惯量（0.045~0.065 kg·m^2），供 PID 分支使用
                    .kv_viscous = 0.0f,
                    .kc_coulomb = 0.10f,       // 取 -18°~+14° 实测库仑摩擦 0.153±0.016 N·m 的 ~65% 保守补偿
                    .coulomb_smooth_omega = 0.1f,
                    .kg_gravity = 2.9588f,     // 整机 CAD 满配重；空配重台架拟合为 1.603±0.021 N·m 验证连杆曲线一致
                    .gravity_zero_angle = 0.11868f, // +6.80 deg，与 pitch_gravity_comp 同步
                    .omega_ff_limit = 12.0f,
                    .acc_ff_limit = 40.0f,     // 限制 TD ±120 rad/s^2 切换尖峰
                    .output_ff_limit = 4.0f,
                    .lpf_cutoff_hz = 30.0f,
                },
            // 2027 重装实测：m=4.977kg, r=60.6208mm, phi_CoM=+6.80°(+0.11868rad),
            // 1×TF10 黄弹簧 (L0=100mm, k=1960 N/m), 120mm 光轴 + 10mm 上套筒 => L_seat=130mm, L_rest_eff=30mm
            .pitch_gravity_comp =
                {
                    .enable_gravity = true,
                    .kg_gravity = 2.9588f,
                    .com_phase_rad = 0.11868f,
                    .spring_mode = kSpringCompLinkage,
                    .linkage_r1 = 0.058630f,
                    .linkage_r2 = 0.023171f,
                    .linkage_angle_offset = -1.243871f,
                    .linkage_rest_length = 0.0300f,
                    .linkage_stiffness = 1960.0f,
                    .linkage_preload = 0.0f,
                    .linkage_torque_sign = 1.0f,
                    .linkage_tension_only = true,
                    .output_limit = 4.0f,
                },
            .pitch_td_r = 120.0f,
            .pitch_td_h = 0.015f,
            .pitch_torque_max = 6.0f,
            .use_imu_pitch_gravity_comp = false, // 控制板非固连阶段禁用底盘 IMU 三维重力投影，纯 pitch_rel 补偿
            .dm_temp_warn_c = 70.0f,
            .dm_temp_max_c = 85.0f,
            .dm_probe_period_ms = 50U,
            .dm_enable_retry_ms = 50U,
            .dm_clear_err_retry_ms = 100U,
            .dm_safe_disable_period_ms = 20U,
        },
    .shoot =
        {
            .friction_ladrc =
                {
                    .omega_0 = 80.0f,
                    .omega_c = 20.0f,
                    .b0 = 530.0f, // 台架三段斜坡实测辨识 b0≈530 rad/(s²·A)，J≈2.95e-5 kg·m²，650 rad/s 稳态 std≈1.0 rad/s
                    .period_ms = 1U,
                },
            .friction_ramp_rise_rate = 600.0f,
            .friction_ramp_fall_rate = 800.0f,
            .friction_ready_tolerance = 30.0f,
            .friction_min_fire_omega = 100.0f,
            .dial_pos_pid =
                {
                    .kp = 10.0f,
                    .ki = 0.0f,
                    .kd = 0.0f,
                    .sampling_time = 0.001f,
                    .inv_dt = 1000.0f,
                    .is_derivativeonfeedback_enabled = true,
                    .is_antiwindup_enabled = true,
                    .output_max = 15.0f,
                    .integral_max = 0.5f,
                },
            .dial_vel_pid =
                {
                    .kp = 0.5f,
                    .ki = 2.0f,
                    .kd = 0.0f,
                    .sampling_time = 0.001f,
                    .inv_dt = 1000.0f,
                    .is_derivativeonfeedback_enabled = true,
                    .is_antiwindup_enabled = true,
                    .output_max = 6.0f,
                    .integral_max = 2.0f,
                },
            .dial_torque_max = 6.0f,
            .dial_shot_duration_s = 0.05f,
            .dial_powered_by_chassis = true,
            // 与 Yaw 同型号 DM4310，复用实测换算的输出轴力矩域功率模型初值
            .dial_power_model =
                {
                    .copper_loss = 1.15f,
                    .torque_constant = 1.0f,
                    .iron_loss = 0.025f,
                    .idle_loss = 1.5f,
                },
            .jam_angle_err_rad = 0.15f,
            .jam_omega_thresh = 0.3f,
            .jam_torque_thresh = 3.5f,
            .jam_detect_ms = 150U,
            .unjam_reverse_angle = 0.4f,
            .unjam_duration_ms = 200U,
            .single_fire_window_ms = 100U,
            .jam_max_retries = 3U,
            .friction_temp_warn_c = 70.0f,
            .friction_temp_max_c = 85.0f,
            .dial_temp_warn_c = 70.0f,
            .dial_temp_max_c = 85.0f,
            .is_42mm_shooter = true,
            .heat_margin = 100U, // RoboMaster 42mm 单发热量为 100，至少预留 1 发完整热量防超热量扣血
            .allow_fire_without_referee = true,
        },
    .input =
        {
            .stick_deadband = 15,
            .stick_full_scale = 660.0f,
            .rc_yaw_rate_max = 1.5f,
            .rc_pitch_rate_max = 1.2f,
            .mouse_yaw_sens = 0.0025f,
            .mouse_pitch_sens = 0.0020f,
            .mouse_pitch_dir = -1.0f,
            .mouse_precision_scale = 0.4f,
            .kb_normal_speed_scale = 0.7f,
            .kb_boost_speed_scale = 1.0f,
            .kb_slow_speed_scale = 0.35f,
            .burst_hold_ms = 250U,
            .wheel_spin_threshold = 300,
            .enable_keymouse = false, // 考核仅用 DT7；SW2 上位作为云台底盘分离模式
            .enable_spin = false,     // 控制板未固连/无 IMU 补偿期间暂禁小陀螺
        },
    .imu =
        {
            .lever_arm = {0.0f, 0.0f, 0.0f}, // TBD：底盘板载 IMU 指向质心的杆臂向量 (m)
            .lever_arm_diff_lpf = 0.01f,
            .use_install_matrix = false,
            .install_matrix = {1.0f, 0.0f, 0.0f,
                               0.0f, 1.0f, 0.0f,
                               0.0f, 0.0f, 1.0f},
            .temp_read_divider = 50U,
            .heater_warmup_timeout_ms = 0U, // 非阻塞后台恒温加热，避免冷启动卡顿
            .heater_warmup_tolerance_c = 1.5f,
            .enable_zupt = true,
        },
    .vision =
        {
            .enabled = false,
            .allow_auto_fire = false,
            .default_bullet_speed = 15.5f, // 42mm 标称初速 (m/s)，首弹前兜底
            .max_extrapolate_s = 0.015f,
            .tx_period_ms = 2U,            // 500 Hz 上行云台世界姿态
            .max_yaw_accel_ff = 60.0f,
            .max_pitch_accel_ff = 40.0f,
        },
};

/**
 * @brief 初始化设备及通信，在 FreeRTOS 任务创建前调用一次
 */
void AppConfigInit(void)
{
  if (g_app_tuning_config.vision.enabled)
  {
    VisionProtocolInit();
  }

  Dt7Init();
  if (g_app_communication_config.remote_huart != NULL)
  {
    UartInit(g_app_communication_config.remote_huart, Dt7RxCallback);
  }

  if (g_app_communication_config.referee_rx_huart != NULL ||
      g_app_communication_config.referee_tx_huart != NULL)
  {
    RefereeInit(&g_referee, g_app_communication_config.referee_rx_huart,
                g_app_communication_config.referee_tx_huart);
  }

  RobotAppHardwareInit();
  (void)DebugProtocolInit(g_app_communication_config.host_huart,
                          &g_app_tuning_config);
}
