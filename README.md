# 2027 重装工程机器人电控固件 (`2027_heavy_engineer`)

基于 `caliper` 架构的 **零 CubeMX 依赖** STM32H723VG 单板电控固件。当前完整形态考核阶段采用**单控板（暂未固连底盘）、已装滑环（Yaw 无限位）、纯 DT7 遥控、无超级电容（无裁判系统时兜底功率放宽至 `400 W`）**配置。

---

## 硬件拓扑与联调进度

### 子系统状态总览

| 子系统 | 总线 / 外设 | 状态 | 说明 |
| --- | :---: | :---: | --- |
| **云台上部（Pitch + 双摩擦轮）** | `FDCAN3`（经滑环） | **✅ 已完成** | Pitch 零位/软限位/串级 PID/前馈及双摩擦轮映射与 LADRC 均已在台架验证定版 |
| **底盘 + 拨弹盘（4× M3508 + DM4310）** | `FDCAN1` | **✅ 已验证** | `lx=0.200 m / ly=0.249 m / r=0.076215 m`、正俯视 O 型麦轮、7 槽拨弹盘（`360/7 °`）、`b0=300`（整车初值） |
| **遥控器 / 调试串口** | `UART5` / `UART7` | **✅ 已验证** | DT7 DBUS（`100 kbps 9B E2`）；`UART7` `115200` 经 Horco CMSIS-DAP v2 `COM8` 与 SWD 并发无丢包 |
| 云台塔台下侧（Yaw） | `FDCAN2` | **✅ 整车集成就绪** | 1× DM4310 MIT（`vel_kp=0.55 / ki=0.8 / MIT_kd=0.20 / 3.5 Nm / td_r=40`），滑环无限位，支持失能态 `0xFE` 置零 |
| 板载 IMU（BMI088） | `SPI2` + `TIM3_CH4` 恒温 | ⏸️ 考核禁用补偿 | 控制板暂未固连，`use_imu_yaw_comp` / `use_imu_pitch_gravity_comp` 已关闭 |
| 视觉自瞄 / 键鼠 / 小陀螺 / 裁判 | `USART10` / `USART1` | ⏸️ 考核关闭 | 纯 DT7 控制；`SW2` 下位急停、中位云台跟随（虚拟世界系解耦）、上位分离；禁用小陀螺 |

### 整车电机 ID 与参数映射

源自 [caliper/src/app/app_config.c](caliper/src/app/app_config.c)：

| 机构 / 电机 | 总线 | 型号 / 减速比 | 发送 ID | 反馈 ID | 方向 | 关键定版参数 / 备注 |
| --- | :---: | :---: | :---: | :---: | :---: | --- |
| **Pitch** (`gimbal_pitch`) | `FDCAN3` | DM4310（MIT, 1:1） | `0x02` | `0x12` | `-1.0` | **✅** 硬件 `0xFE` 水平零点（`zero_angle = 0.0f`）；临时软限位 `-0.27..+1.13 rad` |
| **左摩擦轮** (`kAppFrictionLeft`) | `FDCAN3` | M3508（无减速箱 1:1） | `0x200` | `0x202` | `+1.0` | **✅** 实测物理左轮（C620 ID 2），向前出弹为正 |
| **右摩擦轮** (`kAppFrictionRight`) | `FDCAN3` | M3508（无减速箱 1:1） | `0x200` | `0x201` | `-1.0` | **✅** 实测物理右轮（C620 ID 1），向前出弹为正 |
| **Yaw** (`gimbal_yaw`) | `FDCAN2` | DM4310（MIT, 1:1） | `0x01` | `0x11` | `+1.0` | **✅** 滑环无限位；串级 PID（`0.55 / 0.8 / MIT_kd=0.20 / 3.5 Nm`）+ 失能态 `0xFE` 硬件置零 |
| **拨弹盘** (`shoot_dial`) | `FDCAN1` | DM4310（MIT, 1:1） | `0x03` | `0x13` | `+1.0` | **✅** 7 槽拨弹盘（单发 `360/7 °`）；与底盘共用 `FDCAN1` |
| **底盘 LF / LB / RB / RF** | `FDCAN1` | M3508（19:1 减速箱） | `0x200` | `0x201..0x204` | `+1 / +1 / -1 / -1` | **✅** 实测 `lx=0.200 m, ly=0.249 m, r=0.076215 m`，正俯视 O 型麦轮 |

### 完整形态考核精简配置（`app_config.c`）

- **纯 DT7 操控与保守限速**：`enable_keymouse = false`、`enable_spin = false`（控制板未固连/无 IMU 补偿期间暂禁小陀螺）；`SW2` 下位急停、中位云台跟随（无 IMU 时通过扣除 `chassis_omega_cmd * dt` 实现虚拟世界系解耦）、上位云台底盘分离；首次联调保守上限 `max_speed = 1.5f` m/s、`max_omega = 3.0f` rad/s、`rc_yaw_rate_max = 1.5f` rad/s、`rc_pitch_rate_max = 1.2f` rad/s。
- **滑环无限位与摩擦轮单向保护**：`yaw_min = 0.0f`、`yaw_max = 0.0f`（Yaw 连续多圈转动，支持 `seria` 失能态 `0xFE` 置零与 `MIT Local Kd` 在线调阻尼）；双摩擦轮采用单向电流限幅 `[0, limit]`、归零立即失能自由滑行并按双轮在线态动态门控（不触发全局急停）。
- **控制律与传感器裁剪**：`use_ladrc_vel_loop = false`（启用台架已验证的串级 PID）、`use_imu_yaw_comp = false`、`use_imu_pitch_gravity_comp = false`、`vision.enabled = false`（跳过 `USART10` 初始化与 500 Hz 上行）、无裁判系统兜底功率上限 `fallback_power_limit = 400.0f` W。

### 云台（`FDCAN3`）已定版参数

- **Pitch 零位与限位**：水平位置通过 `0xFE` 保存为硬件零点（`zero_angle = 0.0f`，行程 `-0.27..+1.13 rad` 远离 `±π` 边界以避免上电回绕）；无下盖板临时软限位 `pitch_min = -0.27f`、`pitch_max = 1.13f`。
- **Pitch 串级 PID 与摩擦前馈**：`pitch_pos_pid.kp = 21.5f`、`pitch_vel_pid.kp = 1.25f`、`pitch_vel_pid.ki = 2.0f`（稳态误差 `0.01°~0.03°`，避开 `>= 1.6` 时的 50 Hz 锯齿区）；库仑摩擦前馈 `pitch_ff.kc_coulomb = 0.10f`（实测 `0.153 ± 0.016 N·m` 的 ~65% 保守补偿）。
- **Pitch 重力 + TF10 弹簧连杆补偿**：满配重模型 `kg_gravity = 2.9588f`、`com_phase_rad = 0.11868f`（`+6.80°`），连杆 `r1 = 0.058630 m`、`r2 = 0.023171 m`、`offset = -1.243871 rad`、`rest_length = 0.0300 m`、`k = 1960 N/m`（空配重全行程拟合 `1.603 ± 0.021 N·m`，验证连杆曲线一致性）。
- **Pitch 动态前馈**：启用惯性加速度前馈 `ka_acc = 0.035f`（供 PID 分支使用；`pitch_vel_ladrc` 保留待实车复核）。
- **双摩擦轮 1 阶 LADRC**：`omega_0 = 80.0f`、`omega_c = 20.0f`、`b0 = 530.0f`（三段斜坡实测辨识，全速段峰值电流降低 63%，`650 rad/s` 稳态波动 `std ≈ 1.0 rad/s`，左右同步差 `< 0.1 rad/s`）。
- **后续机械收尾**：待下盖板及整机配重装全后，复测 Pitch 下限位（预期放宽至约 `-0.65f`）并微调满配重 `kg_gravity`。

---

## 核心特性

- **零 `.ioc` / CubeMX 依赖**：由 [`stm32cube_cli`](https://github.com/Zerius486/stm32cube_cli)（`v1.1.0`）读取 [stm32.toml](stm32.toml) 生成 `generated/`（时钟树、外设/DMA、`linker.ld`、`board_core_init()` 与声明式 `[mpu.regions.*]` / `zero_init = true`）。
- **D-Cache + DMA 硬件一致性保护**：`board_core_init()` 在启用 I-Cache / D-Cache 前完成 MPU 配置与 `NOLOAD` 段清零；`RAM_D2`（`0x30000000`, `32 KB`）设为 Normal Non-Cacheable，所有 DMA1/DMA2 缓冲区放入 `.dma_buffer` 并 32 字节对齐；外部 FMC/OCTOSPI 区域屏蔽推测访问以防 AXI 死锁。
- **单板固连底盘 IMU 架构**：板载 BMI088（驻留 `.dtcmram`）提供底盘姿态与角速度，用于 Yaw 世界系补偿和 3D 坡面重力投影；Pitch 速度环直接使用 DM4310 编码器角速度 `pitch_rel_omega`。
- **分层模块化 C11 架构**：
  - `caliper/inc/bsp` & `caliper/src/bsp`：UART（Circular DMA 环形收发 + 动态波特率）、SPI、FDCAN（1/2/3）、PWM、IWDG、环形流、耗时剖析与临界区原语；
  - `caliper/inc/device` & `caliper/src/device`：DJI/DM/LK 电机、BMI088 IMU、DT7 遥控器与统一外设守护状态机 `PeripheralGuard`（断连/失能/故障强制零输出）；
  - `caliper/inc/algorithm` & `caliper/src/algorithm`：纯 C11 矩阵运算、IMU EKF、PID / ZOH LADRC / Fhan TD / 重力与弹簧连杆补偿（`alg_gravity_comp`）/ 前馈 / 功率分配 / 底盘动力学与在线系统辨识；
  - `caliper/inc/app` & `caliper/src/app`：FreeRTOS 多任务（`Manager` / `Gimbal` / `Chassis` / `Shoot`）、裁判系统（`RMUL`/`RMUC` 编译期切换）、视觉协议（对齐 `vernier`）与 `seria` 双向调试协议（`app_debug` / `app_seria_link`）。
- **主机 C11 白盒测试**：`tests/host/` 提供 12 项零硬件依赖主机测试（覆盖外设守护、驱动、RMUL/RMUC 协议、控制算法、LADRC、`app_seria_link`、整车逻辑与调试协议）。

---

## 目录结构

```text
2027_heavy_engineer/
├── stm32.toml                       # 声明式硬件配置（时钟、MPU、NOLOAD 清零、外设与 DMA）
├── CMakeLists.txt                   # 顶层构建（整车固件 + 5 个 Bring-up Demo）
├── CMakePresets.json                # Debug / Release / Bringup*Demo Ninja 预设
├── board/                           # 板级启动、FreeRTOS 线程创建与内核配置
├── caliper/
│   ├── inc/                         # 公共头文件（bsp / device / algorithm / app）
│   └── src/                         # 对应实现源码（bsp / device / algorithm / app）
├── demos/
│   ├── bringup_zero/                # DM4310 零位与行程测算 Demo（无控制）
│   ├── bringup_motor/               # DM4310 匀速与纯力矩诊断 Demo
│   ├── bringup_axis/                # 单轴带护栏闭环 + 重力/弹簧连杆补偿 Demo
│   ├── bringup_friction/            # 无遥控双摩擦轮 1 阶 LADRC 调参 Demo
│   ├── bringup_chassis/             # 底盘 4×M3508 + DT7 + 拨弹盘 DM4310（FDCAN1）联调 Demo
│   ├── bringup_selftest/            # 零力矩全车 9 电机/3 路 CAN/DT7/IMU/裁判自检固件
│   ├── bringup_yaw/                 # 单独 FDCAN2 Yaw 轴调试固件（滑环无限位 + DT7 右摇杆控速 + 默认失能 + MIT kd + TD）
│   └── bringup_upper/               # 单独 FDCAN3 云台上部联调固件（Pitch + 双摩擦轮 + DT7/seria）
├── scripts/
│   └── wiring_self_check.py         # 双模式（110B selftest / 114B caliper）在线/连线自检脚本
├── third_party/                     # FreeRTOS 源码
├── tests/host/                      # 主机 C11 白盒桩测试（12 项，含 RMUL / RMUC）
└── docs/                            # 算法/应用手册、状态机图与 seria v1.4.0 工作区配置
```

---

## 快速构建、Demo 预设与测试

### 1. 环境准备

- 编译工具链：`arm-none-eabi-gcc`、`cmake` (>= 3.22)、`ninja`
- 代码生成与全流程 CLI：`stm32cube_cli`（`v1.1.0`）

```bash
uv tool install git+https://github.com/Zerius486/stm32cube_cli.git@v1.1.0
stm32 doctor
```

### 2. 生成 BSP 与编译整车固件

```bash
stm32 gen
stm32 build          # Debug
stm32 build -r       # Release
stm32 size --top 15

# 编译 RMUC 裁判系统协议变体
cmake -B build/Release-RMUC -G Ninja -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake -DCMAKE_BUILD_TYPE=Release -DREFEREE_MODE=RMUC
cmake --build build/Release-RMUC
```

### 3. 编译 Bring-up Demo（无 DT7 / `seria` 直控）

```bash
cmake --preset BringupZeroDemo && cmake --build --preset BringupZeroDemo
cmake --preset BringupMotorDemo && cmake --build --preset BringupMotorDemo
cmake --preset BringupAxisDemo && cmake --build --preset BringupAxisDemo
cmake --preset BringupFrictionDemo && cmake --build --preset BringupFrictionDemo
cmake --preset BringupChassisDemo && cmake --build --preset BringupChassisDemo
cmake --preset BringupSelftestDemo && cmake --build --preset BringupSelftestDemo
cmake --preset BringupYawDemo && cmake --build --preset BringupYawDemo
cmake --preset BringupUpperDemo && cmake --build --preset BringupUpperDemo
```

### 4. 运行主机 C11 白盒测试与在线自检脚本

```bash
./tests/host/run_all_tests.sh
python3 scripts/wiring_self_check.py --self-test
# 实车连线自检（配合 bringup_selftest.hex，或自动兼容 caliper.hex）
python3 scripts/wiring_self_check.py --port COM8
python3 scripts/wiring_self_check.py --seria-url http://127.0.0.1:17420
```

---

## 文档与工作台配置导航

- [算法原理与数学模型 (`docs/algorithms.md`)](docs/algorithms.md)
- [应用层接入与二次开发手册 (`docs/manual-application.md`)](docs/manual-application.md)
- [外设守护状态机图 (`docs/peripheral_state_machine.pdf`)](docs/peripheral_state_machine.pdf)
- `seria v1.4.0` 工作区配置：
  - [整车调试工作台 (`docs/seria_heavy_engineer.seria.json`)](docs/seria_heavy_engineer.seria.json)
  - [Pitch 零位标定 (`docs/seria_bringup_zero.seria.json`)](docs/seria_bringup_zero.seria.json)
  - [DM4310 电机诊断 (`docs/seria_bringup_motor.seria.json`)](docs/seria_bringup_motor.seria.json)
  - [Pitch 单轴闭环 (`docs/seria_bringup_axis.seria.json`)](docs/seria_bringup_axis.seria.json)
  - [双摩擦轮 LADRC 调参 (`docs/seria_bringup_friction.seria.json`)](docs/seria_bringup_friction.seria.json)
  - [底盘/DT7/拨弹盘联调 (`docs/seria_bringup_chassis.seria.json`)](docs/seria_bringup_chassis.seria.json)
  - [零力矩全车连线自检 (`docs/seria_bringup_selftest.seria.json`)](docs/seria_bringup_selftest.seria.json)
  - [Yaw 单轴调试 (`docs/seria_bringup_yaw.seria.json`)](docs/seria_bringup_yaw.seria.json)
  - [云台上部 Pitch+摩擦轮联调 (`docs/seria_bringup_upper.seria.json`)](docs/seria_bringup_upper.seria.json)

## 开源协议

本项目采用 [MITNC-1.1（MIT + No Capture）](LICENSE) 许可协议（`LicenseRef-MITNC-1.1`）。
