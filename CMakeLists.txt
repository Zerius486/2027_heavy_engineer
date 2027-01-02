cmake_minimum_required(VERSION 3.22)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

project(caliper LANGUAGES C ASM)

add_executable(${CMAKE_PROJECT_NAME})

include(generated/stm32_generated.cmake)

# 固件应用模式切换: ROBOT (默认整车固件) / BRINGUP_ZERO_DEMO / BRINGUP_MOTOR_DEMO / BRINGUP_AXIS_DEMO / BRINGUP_FRICTION_DEMO / BRINGUP_CHASSIS_DEMO / BRINGUP_SELFTEST_DEMO / BRINGUP_YAW_DEMO / BRINGUP_UPPER_DEMO
set(CALIPER_APP_MODE "ROBOT" CACHE STRING "Application firmware mode: ROBOT, BRINGUP_ZERO_DEMO, BRINGUP_MOTOR_DEMO, BRINGUP_AXIS_DEMO, BRINGUP_FRICTION_DEMO, BRINGUP_CHASSIS_DEMO, BRINGUP_SELFTEST_DEMO, BRINGUP_YAW_DEMO, or BRINGUP_UPPER_DEMO")
set_property(CACHE CALIPER_APP_MODE PROPERTY STRINGS "ROBOT" "BRINGUP_ZERO_DEMO" "BRINGUP_MOTOR_DEMO" "BRINGUP_AXIS_DEMO" "BRINGUP_FRICTION_DEMO" "BRINGUP_CHASSIS_DEMO" "BRINGUP_SELFTEST_DEMO" "BRINGUP_YAW_DEMO" "BRINGUP_UPPER_DEMO")
if(NOT CALIPER_APP_MODE STREQUAL "ROBOT" AND NOT CALIPER_APP_MODE STREQUAL "BRINGUP_ZERO_DEMO" AND NOT CALIPER_APP_MODE STREQUAL "BRINGUP_MOTOR_DEMO" AND NOT CALIPER_APP_MODE STREQUAL "BRINGUP_AXIS_DEMO" AND NOT CALIPER_APP_MODE STREQUAL "BRINGUP_FRICTION_DEMO" AND NOT CALIPER_APP_MODE STREQUAL "BRINGUP_CHASSIS_DEMO" AND NOT CALIPER_APP_MODE STREQUAL "BRINGUP_SELFTEST_DEMO" AND NOT CALIPER_APP_MODE STREQUAL "BRINGUP_YAW_DEMO" AND NOT CALIPER_APP_MODE STREQUAL "BRINGUP_UPPER_DEMO")
    message(FATAL_ERROR "Invalid CALIPER_APP_MODE='${CALIPER_APP_MODE}'. Expected 'ROBOT', 'BRINGUP_ZERO_DEMO', 'BRINGUP_MOTOR_DEMO', 'BRINGUP_AXIS_DEMO', 'BRINGUP_FRICTION_DEMO', 'BRINGUP_CHASSIS_DEMO', 'BRINGUP_SELFTEST_DEMO', 'BRINGUP_YAW_DEMO', or 'BRINGUP_UPPER_DEMO'.")
endif()

# 裁判系统通信协议模式切换: RMUL (高校联盟赛，默认) 或 RMUC (高校超级对抗赛)
set(REFEREE_MODE "RMUL" CACHE STRING "Referee protocol mode: RMUC or RMUL")
set_property(CACHE REFEREE_MODE PROPERTY STRINGS "RMUC" "RMUL")
if(NOT REFEREE_MODE STREQUAL "RMUC" AND NOT REFEREE_MODE STREQUAL "RMUL")
    message(FATAL_ERROR "Invalid REFEREE_MODE='${REFEREE_MODE}'. Expected 'RMUC' or 'RMUL'.")
endif()

# FreeRTOS static library (isolated from stm32cube_cli generated/)
set(FREERTOS_SOURCES
    "third_party/freertos/Source/portable/Common/mpu_wrappers_v2.c"
    "third_party/freertos/Source/croutine.c"
    "third_party/freertos/Source/event_groups.c"
    "third_party/freertos/Source/list.c"
    "third_party/freertos/Source/queue.c"
    "third_party/freertos/Source/stream_buffer.c"
    "third_party/freertos/Source/tasks.c"
    "third_party/freertos/Source/timers.c"
    "third_party/freertos/Source/CMSIS_RTOS_V2/cmsis_os2.c"
    "third_party/freertos/Source/portable/MemMang/heap_4.c"
    "third_party/freertos/Source/portable/GCC/ARM_CM4F/port.c"
)
add_library(FreeRTOS STATIC ${FREERTOS_SOURCES})
target_include_directories(FreeRTOS PUBLIC
    "board"
    "third_party/freertos/Source/include"
    "third_party/freertos/Source/CMSIS_RTOS_V2"
    "third_party/freertos/Source/portable/GCC/ARM_CM4F"
    "third_party/freertos/CMSIS_RTOS2/Include"
)
target_link_libraries(FreeRTOS PUBLIC stm32_bsp)
target_compile_options(FreeRTOS PRIVATE
    ${STM32_TARGET_FLAGS}
    -fdata-sections
    -ffunction-sections
    $<$<CONFIG:Debug>:-Og -g3>
    $<$<CONFIG:Release>:-O2 -g0>
)

# Application, Device, Algorithm, BSP, and Board sources
if(CALIPER_APP_MODE STREQUAL "BRINGUP_ZERO_DEMO")
    set(CALIPER_OUTPUT_NAME "bringup_zero")
    set(CALIPER_SOURCES
        "board/board_main.c"
        "demos/bringup_zero/bringup_zero_demo.c"
        "caliper/src/app/app_seria_link.c"
        "caliper/src/bsp/bsp_fdcan.c"
        "caliper/src/bsp/bsp_stream.c"
        "caliper/src/bsp/bsp_uart.c"
        "caliper/src/device/dev_dm_motor.c"
        "caliper/src/device/dev_peripheral.c"
        "caliper/src/algorithm/alg_conversion.c"
        "caliper/src/algorithm/alg_crc.c"
    )
elseif(CALIPER_APP_MODE STREQUAL "BRINGUP_MOTOR_DEMO")
    set(CALIPER_OUTPUT_NAME "bringup_motor")
    set(CALIPER_SOURCES
        "board/board_main.c"
        "demos/bringup_motor/bringup_motor_demo.c"
        "caliper/src/app/app_seria_link.c"
        "caliper/src/bsp/bsp_fdcan.c"
        "caliper/src/bsp/bsp_stream.c"
        "caliper/src/bsp/bsp_uart.c"
        "caliper/src/device/dev_dm_motor.c"
        "caliper/src/device/dev_peripheral.c"
        "caliper/src/algorithm/alg_conversion.c"
        "caliper/src/algorithm/alg_crc.c"
        "caliper/src/algorithm/alg_pid.c"
        "caliper/src/algorithm/alg_motion.c"
    )
elseif(CALIPER_APP_MODE STREQUAL "BRINGUP_AXIS_DEMO")
    set(CALIPER_OUTPUT_NAME "bringup_axis")
    set(CALIPER_SOURCES
        "board/board_main.c"
        "demos/bringup_axis/bringup_axis_demo.c"
        "caliper/src/app/app_seria_link.c"
        "caliper/src/bsp/bsp_fdcan.c"
        "caliper/src/bsp/bsp_stream.c"
        "caliper/src/bsp/bsp_uart.c"
        "caliper/src/device/dev_dm_motor.c"
        "caliper/src/device/dev_peripheral.c"
        "caliper/src/algorithm/alg_conversion.c"
        "caliper/src/algorithm/alg_crc.c"
        "caliper/src/algorithm/alg_pid.c"
        "caliper/src/algorithm/alg_motion.c"
        "caliper/src/algorithm/alg_gravity_comp.c"
    )
    # 注入 2027 重装实测 Pitch 标定参数（水平位置通过 0xFE 写入硬件零点，zero_angle 归零）
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
        BRINGUP_MOTOR_DIR=-1
        BRINGUP_AXIS_ZERO_ANGLE=0.0f
        BRINGUP_AXIS_MIN_RAD=-0.27f
        BRINGUP_AXIS_MAX_RAD=1.13f
        BRINGUP_GRAV_KG=2.9588f
        BRINGUP_GRAV_COM_PHASE_RAD=0.11868f
        BRINGUP_SPRING_MODE=kSpringCompLinkage
        BRINGUP_LINKAGE_R1=0.058630f
        BRINGUP_LINKAGE_R2=0.023171f
        BRINGUP_LINKAGE_OFFSET=-1.243871f
        BRINGUP_LINKAGE_REST_LEN=0.0300f
        BRINGUP_LINKAGE_STIFFNESS=1960.0f
        BRINGUP_LINKAGE_PRELOAD=0.0f
        BRINGUP_LINKAGE_SIGN=1.0f
        BRINGUP_LINKAGE_TENSION_ONLY=true
    )
elseif(CALIPER_APP_MODE STREQUAL "BRINGUP_FRICTION_DEMO")
    set(CALIPER_OUTPUT_NAME "bringup_friction")
    set(CALIPER_SOURCES
        "board/board_main.c"
        "demos/bringup_friction/bringup_friction_demo.c"
        "caliper/src/app/app_seria_link.c"
        "caliper/src/bsp/bsp_fdcan.c"
        "caliper/src/bsp/bsp_stream.c"
        "caliper/src/bsp/bsp_uart.c"
        "caliper/src/device/dev_dji_motor.c"
        "caliper/src/device/dev_peripheral.c"
        "caliper/src/algorithm/alg_conversion.c"
        "caliper/src/algorithm/alg_crc.c"
        "caliper/src/algorithm/alg_ladrc.c"
        "caliper/src/algorithm/alg_pid.c"
        "caliper/src/algorithm/alg_motion.c"
    )
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
        BRINGUP_FRIC_LEFT_RX_ID=0x202U
        BRINGUP_FRIC_LEFT_DIR=1
        BRINGUP_FRIC_RIGHT_RX_ID=0x201U
        BRINGUP_FRIC_RIGHT_DIR=-1
    )
elseif(CALIPER_APP_MODE STREQUAL "BRINGUP_CHASSIS_DEMO")
    set(CALIPER_OUTPUT_NAME "bringup_chassis")
    set(CALIPER_SOURCES
        "board/board_main.c"
        "demos/bringup_chassis/bringup_chassis_demo.c"
        "caliper/src/app/app_seria_link.c"
        "caliper/src/bsp/bsp_fdcan.c"
        "caliper/src/bsp/bsp_stream.c"
        "caliper/src/bsp/bsp_uart.c"
        "caliper/src/device/dev_dji_dt7.c"
        "caliper/src/device/dev_dji_motor.c"
        "caliper/src/device/dev_dm_motor.c"
        "caliper/src/device/dev_peripheral.c"
        "caliper/src/algorithm/alg_conversion.c"
        "caliper/src/algorithm/alg_crc.c"
        "caliper/src/algorithm/alg_kinetics.c"
        "caliper/src/algorithm/alg_ladrc.c"
        "caliper/src/algorithm/alg_motion.c"
        "caliper/src/algorithm/alg_pid.c"
    )
elseif(CALIPER_APP_MODE STREQUAL "BRINGUP_SELFTEST_DEMO")
    set(CALIPER_OUTPUT_NAME "bringup_selftest")
    set(CALIPER_SOURCES
        "board/board_main.c"
        "demos/bringup_selftest/bringup_selftest_demo.c"
        "caliper/src/app/app_referee.c"
        "caliper/src/app/app_seria_link.c"
        "caliper/src/bsp/bsp_fdcan.c"
        "caliper/src/bsp/bsp_pwm.c"
        "caliper/src/bsp/bsp_spi.c"
        "caliper/src/bsp/bsp_stream.c"
        "caliper/src/bsp/bsp_uart.c"
        "caliper/src/device/dev_bmi088.c"
        "caliper/src/device/dev_dji_dt7.c"
        "caliper/src/device/dev_dji_motor.c"
        "caliper/src/device/dev_dm_motor.c"
        "caliper/src/device/dev_peripheral.c"
        "caliper/src/algorithm/alg_conversion.c"
        "caliper/src/algorithm/alg_crc.c"
        "caliper/src/algorithm/alg_euler.c"
        "caliper/src/algorithm/alg_imu_eskf.c"
        "caliper/src/algorithm/alg_ladrc.c"
        "caliper/src/algorithm/alg_matrix.c"
        "caliper/src/algorithm/alg_motion.c"
        "caliper/src/algorithm/alg_pid.c"
        "caliper/src/algorithm/alg_quaternion.c"
    )
elseif(CALIPER_APP_MODE STREQUAL "BRINGUP_YAW_DEMO")
    set(CALIPER_OUTPUT_NAME "bringup_yaw")
    set(CALIPER_SOURCES
        "board/board_main.c"
        "demos/bringup_yaw/bringup_yaw_demo.c"
        "caliper/src/app/app_seria_link.c"
        "caliper/src/bsp/bsp_fdcan.c"
        "caliper/src/bsp/bsp_stream.c"
        "caliper/src/bsp/bsp_uart.c"
        "caliper/src/device/dev_dji_dt7.c"
        "caliper/src/device/dev_dm_motor.c"
        "caliper/src/device/dev_peripheral.c"
        "caliper/src/algorithm/alg_conversion.c"
        "caliper/src/algorithm/alg_crc.c"
        "caliper/src/algorithm/alg_pid.c"
        "caliper/src/algorithm/alg_td_nl.c"
    )
elseif(CALIPER_APP_MODE STREQUAL "BRINGUP_UPPER_DEMO")
    set(CALIPER_OUTPUT_NAME "bringup_upper")
    set(CALIPER_SOURCES
        "board/board_main.c"
        "demos/bringup_upper/bringup_upper_demo.c"
        "caliper/src/app/app_seria_link.c"
        "caliper/src/bsp/bsp_fdcan.c"
        "caliper/src/bsp/bsp_stream.c"
        "caliper/src/bsp/bsp_uart.c"
        "caliper/src/device/dev_dji_dt7.c"
        "caliper/src/device/dev_dji_motor.c"
        "caliper/src/device/dev_dm_motor.c"
        "caliper/src/device/dev_peripheral.c"
        "caliper/src/algorithm/alg_conversion.c"
        "caliper/src/algorithm/alg_crc.c"
        "caliper/src/algorithm/alg_gravity_comp.c"
        "caliper/src/algorithm/alg_ladrc.c"
        "caliper/src/algorithm/alg_motion.c"
        "caliper/src/algorithm/alg_pid.c"
    )
else()
    set(CALIPER_OUTPUT_NAME "caliper")
    file(GLOB_RECURSE CALIPER_SOURCES CONFIGURE_DEPENDS
        "board/*.c"
        "caliper/src/bsp/*.c"
        "caliper/src/device/*.c"
        "caliper/src/algorithm/*.c"
        "caliper/src/app/*.c"
    )
endif()
target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${CALIPER_SOURCES})
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    "board"
    "caliper/inc/bsp"
    "caliper/inc/device"
    "caliper/inc/algorithm"
    "caliper/inc/app"
)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    REFEREE_MODE_${REFEREE_MODE}=1
)
target_link_libraries(${CMAKE_PROJECT_NAME} PRIVATE
    FreeRTOS
)

stm32_configure_target(${CMAKE_PROJECT_NAME} OUTPUT_NAME "${CALIPER_OUTPUT_NAME}")
