/**
 * @file app_cfg.h
 * @brief all_rudder_gimbal 应用配置：开发板选择、模块开关、串口分配
 * @note 基础框架阶段：开关按 half_rudder_gimbal 预置；尚未接线的模块可以关掉以省 Flash。
 *       切换开发板只需改 DEVELOPMENT_BOARD / HAL_CONFIG_NAME，并确认下方 UART 分支。
 */

#ifndef __APP_CFG_H
#define __APP_CFG_H

/* 锁定 BetaRobot 主仓库版本；未定义或版本不匹配时 BetaRobot_version.h 会 #error */
#define APP_LOCKED_BETAROBOT_VERSION 20261222111746
#include "BetaRobot_version.h"

#include "bsp_map.h"
#include "robot_def.h"

/*============================================
 *              模块开关（定义 = 编入）
 *============================================*/
/* ---- 系统与基础库 ---- */
#define BSP_SYS_STATUS_USED      // 系统状态计数（app 初始化错误 / FreeRTOS 任务超时）
#define BSP_DWT_CYCCNT_USED      // DWT CYCCNT 微秒时基（日志/任务耗时统计的基础）
#define BSP_FREERTOS_USED        // FreeRTOS 静态创建封装
#define BSP_FREERTOS_STATUS_USED // FreeRTOS 运行状态（钩子 + 空闲任务状态快照）
#define LIB_MATH_USED            // 数学库（向量/矩阵/四元数/三角函数）
#define LIB_MATH_TRIG_LUT_USED   // 自研查表三角函数 Lib_Math_*LUT
#define LIB_FORMAT_USED          // 快速格式化（零除法整数转换，bsp_log 依赖）

/* ---- 外设 ---- */
#define BSP_GPIO_USED         // GPIO 管理 + EXTI（BMI088 片选 / DRDY 中断）
#define BSP_SPI_USED          // SPI（BMI088 / LCD）
#define BSP_TIM_USED          // 定时器（PWM / 编码器）
#define BSP_USART_USED        // 串口（SBUS / VOFA / 日志 / 视觉）
#define BSP_CAN_USED          // CAN（FDCAN / BXCAN）
#define BSP_CAN_LIST_LUT_USED // CAN 接收中断标准 ID LIST 模式按 ID 查表加速

/* ---- 控制与算法库 ---- */
#define LIB_FSM_TABLE_USED     // 表驱动状态机
#define LIB_ARBITER_USED
#define LIB_INTERLOCK_USED
#define LIB_SIGNAL_USED
#define LIB_INPUT_USED
#define LIB_REARM_USED
#define LIB_SEQUENCE_USED
#define LIB_CONSTRAINT_USED
#define LIB_FAULT_USED
#define LIB_MUSIC_USED         // 音频脉冲数组（报警音效，drv_buzzer_simple 依赖）
#define LIB_CRC_USED           // 软件 CRC 计算（comm 协议 PROTO_EXT / PROTO_VISUAL 依赖）
#define LIB_CRC_TABLES_USED    // CRC 常用算法 Flash 表（协议 CRC8 查表加速）
#define LIB_HAMMING_USED       // 汉明码纠错（PROTO_EXT 的扩展缩短 SECDED 依赖）
#define LIB_PID_USED           // PID 控制器（lib_motor / axis_pid_lite 依赖）
#define LIB_LQR_USED
#define LIB_ESKF_USED          // 通用误差状态 KF（ESKF 版 BMI088 模块依赖）
#define LIB_IMU_PREPROC_USED   // IMU 预处理（标定→安装矩阵/杆臂→质量指标）
#define LIB_MOTOR_USED         // 三级级联 PID + 反馈后处理（云台三轴控制核）
#define LIB_AXIS_PID_LITE_USED // 上 Pitch 和 Yaw 单轴控制（PID / LQR / LQI）
#define LIB_TRAJ_USED

/* ---- 驱动 ---- */
#define DRV_BUZZER_USED                // 蜂鸣器驱动（报警与音乐仲裁）
#define DRV_SBUS_USED                  // SBUS 遥控器
#define DRV_DMMOTOR_USED               // DM 电机（纯协议驱动，云台三轴）
#define DRV_BMI088_USED                // BMI088 IMU 驱动
#define DRVLIB_BMI088_KALMAN_ESKF_USED // BMI088 通信 + 预处理 + 四元数 ESKF（控制用）
#define DRV_DJIMOTOR_BROADCAST_USED

/* ---- 通信与系统服务 ---- */
#define DAEMON_USED   // Daemon 看门狗
#define VOFA_USED     // VOFA+ JustFloat 遥测
#define DRV_COMM_USED // 通用通信框架（媒体 + 协议）：底盘 CAN、视觉 USB

/* ---- 日志 ---- */
#define BSP_LOG_USED // 日志输出（还需下方 LOG_UART）

/* ---- 构建产物 ---- */
#define GENERATE_DISASSEMBLY // 生成反汇编文件 .lst
#define GENERATE_READELF     // 生成 readelf 输出文件

/*============================================
 *              开发板 / CubeMX 配置
 *============================================*/
#define DEVELOPMENT_BOARD DM_MC02
#define HAL_CONFIG_NAME DM_MC02

#define VOFA_UART UART_10
#include "app_vofa_cfg.h"

/*============================================
 *              其他参数
 *============================================*/
#define LIB_MATH_TRIG_LUT_SPEED 1 // 0=四分之一表(省flash/象限映射) 1=2π全周期表(无象限映射/更快)
#define LIB_MATH_TRIG_LUT_PREC 3  // 0=低 1=中 2=高 3=满精度(误差<ε=2^-23)

#endif // __APP_CFG_H
