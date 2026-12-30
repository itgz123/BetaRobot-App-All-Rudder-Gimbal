/**
 * @file app_parameter.h
 * @brief all_rudder_gimbal 的**整定参数** —— 只有宏和注释，没有代码。
 *
 * 实机整定 / 调车时要改的常数都放这里：改这些不需要碰控制逻辑
 * （云台速度/加速度、底盘平动速度与跟随前馈、遥控死区与开关阈值、链路超时…）。
 * ⚠ 区别：**机械 / 硬件常数**（关节限位、零位偏置、遥控器通道标定）不在这里，
 *    在 robot_def.h —— 那些是"换机构、换遥控器才改"的量，改了要重新标定这里的整定值。
 */

#ifndef __APP_PARAMETER_H
#define __APP_PARAMETER_H

#include "robot_def.h" /* 机械/硬件常数（chassis_gimbal_offset、FS_SBUS 通道范围） */
#include "lib_math.h"

/*============================================
 *              云台（app_cmd 规划 / app_gimbal 执行）
 *============================================*/
/* 规划器速度、加速度、jerk 上限 (rad/s, rad/s², rad/s³)：满杆对应目标角速度。
 * TODO 数值是 half_rudder_gimbal 的整定起点，待全舵云台实车整定。 */
#define pitch_speed 3.0f
#define pitch_acceleration 50.0f
#define pitch_jerk 1000.0f
#define yaw_speed 3.0f
#define yaw_acceleration 50.0f
#define yaw_jerk 1000.0f

/*============================================
 *              云台电机（DM4310 / 4310P）
 *============================================*/
/* CAN 总线与 ID：必须与 DM 调试助手（上位机）里的设置一致。
 * TODO 全舵云台实车接线确认后改这里（当前按参考车 half_rudder_gimbal 的分配）。 */
#define PITCHDOWN_MOTOR_CAN CAN_3 // 下 pitch
#define PITCHDOWN_MOTOR_CAN_ID 0x002
#define PITCHDOWN_MOTOR_MASTER_ID 0x012
#define PITCHUP_MOTOR_CAN CAN_3 // 上 pitch
#define PITCHUP_MOTOR_CAN_ID 0x003
#define PITCHUP_MOTOR_MASTER_ID 0x013
#define YAW_MOTOR_CAN CAN_2 // yaw
#define YAW_MOTOR_CAN_ID 0x001
#define YAW_MOTOR_MASTER_ID 0x011

/* DM 协议量程：必须与 DM 调试助手一致（助手改了这里也要同步改） */
#define GIMBAL_DM_POS_MAX (3.14159265f) // 位置 ±π (rad)
#define GIMBAL_DM_VEL_RANGE (30.0f)     // 速度 ±30 rad/s
#define GIMBAL_DM_T_RANGE (10.0f)       // 扭矩 ±10 Nm

/* DM 链路：daemon 喂狗阈值 / CAN 发送超时 (ms) */
#define GIMBAL_DM_DAEMON_RELOAD_MS 100
#define GIMBAL_DM_CAN_TIMEOUT_MS 1

/*============================================
 *              三轴控制核（lib_motor 反馈后处理）
 *============================================*/
/* 速度低通 RC (s)：DM 内部测速在静止时有 ±0.04 rad/s 的 Nyquist 抖动，
 * 一阶 RC 只压一半，再串 2 点滑动平均把该分量消掉。TODO 实车整定 */
#define GIMBAL_CTRL_LPF_RC 0.004f
#define GIMBAL_CTRL_DT_MAX_S 0.01f    // 单帧 dt 上限 (s)
#define GIMBAL_CTRL_SPEED_MA_ENABLE 1 // 1 = 速度串联 2 点滑动平均

/*============================================
 *              上 Pitch、Yaw 轴控与下 Pitch 起落机构
 *============================================*/
#include "app_vofa_cfg.h"
/* 上 Pitch 与 Yaw 各自选前馈、激励和闭环。配置表见 BetaRobot/lib/lib_axis_lite/README.md。 */
#define GIMBAL_AXIS_DELAY_MS 5000    // 每次使能后内部激励等待 (ms)，期间按掩码补重力；EXTERNAL 不等
#define GIMBAL_FREQ_MS 2             // 云台控制周期 (ms)，同时决定力矩陷波的采样频率
#define GIMBAL_ENABLE_RESEND_MS 100u // DM 使能命令重发周期 (ms)：电机晚于 STM 上电时也能进 MIT 模式

/* 上 Pitch、Yaw 参数各自独立：
 * 重力 (Nm) = AXIS_GRAVITY × cos(实测角 − GRAVITY_OFFSET [rad])。
 * F (Nm) = 位置偏置 + 库仑幅值 × tanh(参考速度 / FRICTION_WIDTH) + 黏性系数 × 参考速度。
 * 有表时按编码器角查偏置与库仑幅值，无表时偏置为 0，库仑和黏性参数按参考速度方向选取。
 * FRICTION_WIDTH 为 tanh 速度尺度 (rad/s)，填 0 时取符号函数极限；黏性系数单位 Nm·s/rad。
 * FF_DELAY_S 为实测执行器延迟 (s)，仅提前摩擦与惯量；与启动延时无关，0 不提前。
 * NOTCH 中心频率 (Hz)、品质因数 Q、衰减深度 (dB) 按实测共振填写，深度 0 旁路。 */
/* 上 Pitch 恢复 Cmd 串级跟踪。辨识 Yaw 时保持上 Pitch 水平、下 Pitch 直立。 */
#define PITCHUP_AXIS_FF_MASK (AXIS_LITE_FF_GRAVITY | AXIS_LITE_FF_INERTIA | AXIS_LITE_FF_FRICTION)
#define PITCHUP_AXIS_EXCITATION AXIS_LITE_EXC_EXTERNAL
#define PITCHUP_AXIS_LOOP AXIS_PID_LITE_CASCADE
#define PITCHUP_PULSE {.amplitude = 0.1f, .duration = 0.06f, .interval = 1.0f}
/* CV 和 JERK 共用 CH17 编码器区间 2.080～2.660 rad，在软件行程内两端各留 0.08 rad。换基座姿态无需改端点。 */
#define PITCHUP_SCAN_MIN (pitchup_position_1 + 0.08f)
#define PITCHUP_SCAN_MAX (pitchup_position_3 - 0.08f)
/* 备用 CV 速度环：正向到上端换向，负向到下端换档。 */
#define PITCHUP_CV                                                                                                                                             \
    {.speeds = {0.15f, 0.22f, 0.32f, 0.45f, 0.60f}, .num_speeds = 5, .limit_min = PITCHUP_SCAN_MIN, .limit_max = PITCHUP_SCAN_MAX, .encoder_endpoints = true}
/* 单独 JERK 沿用窄行程；BENCHMARK 使用完整软件行程，两者共用五档 V/A/J。 */
#define PITCHUP_JERK                                                                                                                                           \
    {                                                                                                                                                          \
        .position_min = PITCHUP_SCAN_MIN,                                                                                                                      \
        .position_max = PITCHUP_SCAN_MAX,                                                                                                                      \
        .hold_s = 0.5f,                                                                                                                                        \
        .num_levels = 5,                                                                                                                                       \
        .encoder_endpoints = true,                                                                                                                             \
        .levels = {{.vmax = 0.10f, .amax = 2.0f, .jmax = 40.0f, .cycles = 1},                                                                                  \
                   {.vmax = 0.15f, .amax = 3.0f, .jmax = 60.0f, .cycles = 1},                                                                                  \
                   {.vmax = 0.22f, .amax = 5.0f, .jmax = 100.0f, .cycles = 1},                                                                                 \
                   {.vmax = 0.35f, .amax = 5.0f, .jmax = 100.0f, .cycles = 1},                                                                                 \
                   {.vmax = 0.50f, .amax = 5.0f, .jmax = 100.0f, .cycles = 1}},                                                                                \
    }
#define PITCHUP_CHIRP {.start_freq = 2.0f, .end_freq = 60.0f, .amplitude_start = 0.03f, .amplitude_end = 0.03f, .duration = 15.0f, .interval = 1.0f}
#define PITCHUP_MULTISINE {.amplitude_start = 0.01f, .amplitude_end = 0.01f, .duration = 2.0f, .num_freqs = 6}
// 逐档力矩振幅用 Nm，位置振幅用 rad。频率或振幅步进为 0 时保持该量不变。
#define PITCHUP_TORQUE_SINE_SWEEP                                                                                                                              \
    {.start_freq = 1.5f, .freq_step = 1.0f, .amplitude_start = 0.12f, .amplitude_step = 0.0f, .duration = 4.0f, .interval = 0.5f, .num_freqs = 40}
// #define PITCHUP_TORQUE_SINE_SWEEP
//     {.start_freq = 1.5f, .freq_step = 1.0f, .amplitude_start = 0.35f, .amplitude_step = 0.0f, .duration = 4.0f, .interval = 0.5f, .num_freqs = 40}
/* 等待结束时取实测世界角 p0，在 p0～p0+0.16 rad 往返。CH14 依次为 1.5、2.5、3.5 Hz，每档 20 s，循环至失能。
 * 固定基座和 Yaw，下 Pitch 直立，建议 CH17 从约 2.18 rad 起步，避开 2.38 rad 附近的下行速度突变。 */
#define PITCHUP_POSITION_SINE_SWEEP                                                                                                                            \
    {.start_freq = 1.5f, .freq_step = 1.0f, .amplitude_start = 0.08f, .amplitude_step = 0.0f, .duration = 20.0f, .interval = 0.0f, .num_freqs = 3}
#define PITCHUP_SINE {.freq = 1.5f, .amplitude = 0.08f}
/* BENCHMARK：在软件端点间扫描，再等分成 16 级双向移动，每级约 2.65°，停 0.5 s。
 * 最后在水平零点附近做 ±0.04 rad 位置正弦，0.5～4 Hz 每档 12 s，间隔 0.5 s。 */
#define PITCHUP_BENCHMARK_MIN pitchup_position_1
#define PITCHUP_BENCHMARK_MAX pitchup_position_3
#define PITCHUP_BENCHMARK {.step_count = 16, .step_hold_s = 0.5f, .sine_start = pitchup_position_2 - 0.04f}
#define PITCHUP_BENCHMARK_SINE {.start_freq = 0.5f, .freq_step = 0.5f, .amplitude_start = 0.04f, .duration = 12.0f, .interval = 0.5f, .num_freqs = 8}
#define PITCHUP_AXIS_GRAVITY 0.600466f
#define PITCHUP_GRAVITY_OFFSET 0.00922096f // 五姿态拟合相位 (rad)，与 pitchup_load.inc 的偏置配套
#define PITCHUP_AXIS_INERTIA 0.015f
#define PITCHUP_FRICTION_WIDTH 0.03f // 与 pitchup_load.inc 配套的 tanh 速度尺度 (rad/s)
/* 有效查表时用表内偏置及库仑幅值，以下固定库仑值仅在无表或编码器角无效时使用。 */
#define PITCHUP_FRICTION_COULOMB_POS 0.39f
#define PITCHUP_FRICTION_COULOMB_NEG 0.39f
#define PITCHUP_FRICTION_VISCOUS_POS 0.04f
#define PITCHUP_FRICTION_VISCOUS_NEG 0.04f
// #define PITCHUP_FRICTION_WIDTH 0.03f
#define PITCHUP_FF_DELAY_S 0.0f
#define PITCHUP_NOTCH {.sample_hz = 1000.0f / GIMBAL_FREQ_MS, .frequency_hz = 0.0f, .quality = 0.0f, .depth_db = 0.0f}
#define PITCHUP_POS_KP 30.0f
#define PITCHUP_VEL_KP 1.0f
#define PITCHUP_VEL_KI 2.0f
#define PITCHUP_VEL_KAW 2.0f      // 速度 PID / LQI 最终力矩反算增益 (1/s)，0 只做条件积分
#define PITCHUP_VEL_I_LIMIT 1.00f // 积分限幅 (Nm)
/* 切换 AXIS_LOOP 到 LQR/LQI 时，只在初始化根据本轴惯量和控制周期求 K。以下为未上车验证的初始权重。 */
#define PITCHUP_LQR_Q_POSITION 900.0f
#define PITCHUP_LQR_Q_SPEED 0.1f
#define PITCHUP_LQI_Q_INTEGRAL 3600.0f
#define PITCHUP_LQR_R_TORQUE 1.0f
#define PITCHUP_LQI_I_LIMIT 0.25f // 位置误差积分的力矩上限 (Nm)

/* 下 Pitch 起落机构：重力力矩 = 幅值 × cos(连杆相对基座角 − 基座俯仰角)。 */
#define GIMBAL_PITCHDOWN_GRAVITY 2.0f // 重力补偿幅值 (Nm)
/* 直立偏置的施加判据：**只看编码器关节角**（不用含 IMU 的世界系角），
 * 下 pitch 进入 pitchdown_position_max 的这个窗口内就叠加 GIMBAL_PITCHDOWN_TORQUE_BIAS。 */
#define GIMBAL_PITCHDOWN_BIAS_BAND DEG_TO_RAD(5) // 判"到顶"的编码器窗口 (rad)
#define GIMBAL_PITCHDOWN_VEL_KV 1.5f             // 速度环增益（立起中 v_ref=+SLEW，驱动位置增大）
#define GIMBAL_PITCHDOWN_TORQUE_BIAS 2.0f        // 直立时叠加，补偿重力前馈残差
/* 姿态过渡角速度 (rad/s)：下 pitch 的速度环给定；上 pitch 位置设定的限速与前馈 */
#define GIMBAL_POSTURE_SLEW_RATE 2.0f

/* Yaw 闭环频响：底盘固定，下 Pitch 直立、上 Pitch 水平。等待结束后锁定当前航向，独立注入力矩。 */
#define YAW_AXIS_FF_MASK (AXIS_LITE_FF_FRICTION | AXIS_LITE_FF_INERTIA)
#define YAW_AXIS_EXCITATION AXIS_LITE_EXC_EXTERNAL
#define YAW_AXIS_LOOP AXIS_PID_LITE_CASCADE
#define YAW_PULSE {.amplitude = 0.1f, .duration = 0.06f, .interval = 1.0f}
/* 按 IMU 实测航向累计行程，每档正转 720° 再反转 720°。先取中高速平台拟合库仑和黏性，最后两档观察低速爬行。 */
#define YAW_CV {.speeds = {0.30f, 0.50f, 0.80f, 1.20f, 0.16f, 0.08f}, .num_speeds = 6, .wrap_mode = 1, .turns = 2.0f}
#define YAW_JERK                                                                                                                                               \
    {                                                                                                                                                          \
        .position_min = -0.25f, .position_max = 0.25f, .hold_s = 0.5f, .num_levels = 3,                                                                        \
        .levels = {{.vmax = 0.2f, .amax = 1.0f, .jmax = 10.0f, .cycles = 2},                                                                                   \
                   {.vmax = 0.35f, .amax = 1.5f, .jmax = 15.0f, .cycles = 2},                                                                                  \
                   {.vmax = 0.5f, .amax = 2.0f, .jmax = 20.0f, .cycles = 2}}                                                                                   \
    }
#define YAW_CHIRP {.start_freq = 2.0f, .end_freq = 60.0f, .amplitude_start = 0.03f, .amplitude_end = 0.03f, .duration = 15.0f, .interval = 1.0f}
#define YAW_MULTISINE {.amplitude_start = 0.01f, .amplitude_end = 0.01f, .duration = 2.0f, .num_freqs = 6}
// 逐档力矩振幅用 Nm，位置振幅用 rad。频率或振幅步进为 0 时保持该量不变。
/* CH12 为 0.50 N·m 正弦注入，CH14 为 1～50 Hz，间隔为 0。每轮 275 s，循环到失能。
 * 固定目标时参考速度、加速度均为 0，CH9/10 为 0。用 main.py 23 看环路裕度，10 看执行器响应。 */
#define YAW_TORQUE_SINE_SWEEP                                                                                                                                  \
    {.start_freq = 1.0f, .freq_step = 1.0f, .amplitude_start = 0.50f, .amplitude_step = 0.0f, .duration = 5.0f, .interval = 0.5f, .num_freqs = 50}
/* 使能等待 5 s 后取当前航向 p0，参考在 p0 到 p0 + 0.16 rad 之间往返。
 * CH14 依次为 1.5、2.5、3.5 Hz，每档 20 s，循环到失能。录波分析用 main.py 08。 */
#define YAW_POSITION_SINE_SWEEP                                                                                                                                \
    {.start_freq = 1.5f, .freq_step = 1.0f, .amplitude_start = 0.08f, .amplitude_step = 0.0f, .duration = 20.0f, .interval = 0.0f, .num_freqs = 3}
/* BENCHMARK 用 IMU 世界航向，等待结束后从当前航向进场到 +0.37 rad。
 * 与上 Pitch 同行程、同五档 V/A/J。每档往返一次，再双向各走 16 步，最后绕 0 rad 扫频。 */
#define YAW_BENCHMARK_JERK                                                                                                                                     \
    {                                                                                                                                                          \
        .position_min = -0.37f,                                                                                                                                \
        .position_max = 0.37f,                                                                                                                                 \
        .hold_s = 0.5f,                                                                                                                                        \
        .num_levels = 5,                                                                                                                                       \
        .encoder_endpoints = false,                                                                                                                            \
        .levels = {{.vmax = 0.10f, .amax = 2.0f, .jmax = 40.0f, .cycles = 1},                                                                                  \
                   {.vmax = 0.15f, .amax = 3.0f, .jmax = 60.0f, .cycles = 1},                                                                                  \
                   {.vmax = 0.22f, .amax = 5.0f, .jmax = 100.0f, .cycles = 1},                                                                                 \
                   {.vmax = 0.35f, .amax = 5.0f, .jmax = 100.0f, .cycles = 1},                                                                                 \
                   {.vmax = 0.50f, .amax = 5.0f, .jmax = 100.0f, .cycles = 1}},                                                                                \
    }
#define YAW_BENCHMARK {.step_count = 16, .step_hold_s = 0.5f, .sine_start = -0.04f}
#define YAW_BENCHMARK_SINE {.start_freq = 0.5f, .freq_step = 0.5f, .amplitude_start = 0.04f, .duration = 12.0f, .interval = 0.5f, .num_freqs = 8}
#define YAW_TUNE_FREQ_HZ 2.0f // 正弦频率 (Hz)
#define YAW_TUNE_AMP_RAD 0.2f // 正弦幅值 (rad)，从等待结束实测角向正方向运动 2 倍幅值
#define YAW_AXIS_GRAVITY 0.0f // yaw 无重力
#define YAW_GRAVITY_OFFSET 0.0f
#define YAW_AXIS_INERTIA 0.0195f
/* 26-12-27-gimbal/yaw/f.csv 前四档拟合，正反向系数均填正幅值，方向由参考速度决定。 */
#define YAW_FRICTION_WIDTH 0.03f // tanh 过渡宽度试验值 (rad/s)，待低速辨识
#define YAW_FRICTION_COULOMB_POS 0.24673f
#define YAW_FRICTION_COULOMB_NEG 0.29381f
#define YAW_FRICTION_VISCOUS_POS 0.01736f
#define YAW_FRICTION_VISCOUS_NEG 0.03079f
#define YAW_FF_DELAY_S 0.0f
#define YAW_NOTCH {.sample_hz = 1000.0f / GIMBAL_FREQ_MS, .frequency_hz = 0.0f, .quality = 0.0f, .depth_db = 0.0f}
#define YAW_POS_KP 25.0f
#define YAW_VEL_KP 1.0f
#define YAW_VEL_KI 2.0f
#define YAW_VEL_KAW 2.0f     // 速度 PID / LQI 最终力矩反算增益 (1/s)，0 只做条件积分
#define YAW_VEL_I_LIMIT 0.2f // 积分限幅 (Nm)
/* Yaw 状态反馈权重独立于上 Pitch；角度误差仍按 ±π 环绕。 */
#define YAW_LQR_Q_POSITION 625.0f
#define YAW_LQR_Q_SPEED 0.1f
#define YAW_LQI_Q_INTEGRAL 2500.0f
#define YAW_LQR_R_TORQUE 1.0f
#define YAW_LQI_I_LIMIT 0.2f // 位置误差积分的力矩上限 (Nm)

/*============================================
 *              云台姿态过渡 / app 层附加力矩
 *============================================*/
/* 到位判据：下 pitch 距端点的距离 (rad)。立起端紧一点，倒下端松一点
 * （倒下由速度环驱动、到点后只剩重力前馈，实际常停在 min 上方）。 */
#define GIMBAL_POSTURE_STAND_EPS DEG_TO_RAD(5)
#define GIMBAL_POSTURE_LYE_EPS DEG_TO_RAD(5)

/* 倒下许可：直接看 yaw 编码器关节角 θ 是否在 yaw 过洞软件限位
 * [YAW_HOLE_LIMIT_MIN, YAW_HOLE_LIMIT_MAX] 内（robot_def.h），不再有独立的
 * 角度门限和 yaw 速度门限。 */
/* yaw 过洞限位已移到 cmd：cmd 直接用 gimbal 反馈的 yaw_position（IMU 世界系）
 * 和 yaw_motor_position（yaw 编码器）算底盘朝向估计并夹指令，不再使用
 * 原来的“低力矩才更新底盘朝向估计 / 回窗口速度前馈”。同步带柔性通过
 * robot_def.h 的 YAW_HOLE_LIMIT_DIV 缩小软件限位留余量。 */

/* cmd 过洞限位时，gimbal 速度前馈：限幅时用窗口边沿速度（IMU yaw rate − 编码器角速度），
 * 边沿速度做一阶低通并限制变化率，不对实测速度差分。未限幅时跟踪规划器速度。
 * 10ms（截止约 16Hz）。太小压不住 54Hz，太大会让云台跟窗口边沿有滞后。 */
#define YAW_HOLE_SPEED_LPF_TAU_S 0.01f

/*============================================
 *              IMU（BMI088 + ESKF）
 *============================================*/
/* BMI088 通信/采样配置（app 直接 BMI088Register/Config） */
#define GIMBAL_BMI088_SPI SPI_BMI088
#define GIMBAL_BMI088_CS_ACC GPIO_BMI088_CS_ACCEL
#define GIMBAL_BMI088_CS_GYRO GPIO_BMI088_CS_GYRO
#define GIMBAL_BMI088_INT_ACC GPIO_BMI088_INT_ACCEL
#define GIMBAL_BMI088_INT_GYRO GPIO_BMI088_INT_GYRO
#define GIMBAL_BMI088_DAEMON_RELOAD 20
#define GIMBAL_BMI088_DAEMON_FAULT DAEMON_FAULT_NONE
#define GIMBAL_BMI088_ACC_RANGE BMI088_ACC_RANGE_3G // ±3g：取最小量程换分辨率
#define GIMBAL_BMI088_ACC_BWP BMI088_ACC_BWP_NORMAL
#define GIMBAL_BMI088_ACC_ODR BMI088_ACC_ODR_400
#define GIMBAL_BMI088_GYRO_RANGE BMI088_GYRO_RANGE_2000
#define GIMBAL_BMI088_GYRO_CONF BMI088_GYRO_CONF_1000_116
#define GIMBAL_BMI088_WORK_MODE BMI088_MODE_INT // DRDY 中断驱动读取
#define GIMBAL_BMI088_SPI_MODE BSP_DMA_MODE     // INT 模式只能用 IT/DMA（BLOCK 会被拒绝）
#define GIMBAL_BMI088_SPI_TIMEOUT_MS 10

/* 安装杆臂 r = p_IMU − p_基座原点 (m)；安装轴向在 robot_def.h 的
 * GIMBAL_IMU_AXIS_X/Y/Z（机械常数，由安装标定脚本生成）。 */
#define GIMBAL_IMU_POS_X 0.0f
#define GIMBAL_IMU_POS_Y 0.0f
#define GIMBAL_IMU_POS_Z 0.0f

/* 预处理/ESKF：参数含义见 lib_imu_eskf.h；p0_* 的 0 表示用模块缺省 */
#define GIMBAL_IMU_TEMP_LPF_ALPHA 0.01f
#define GIMBAL_IMU_DT_MAX GIMBAL_CTRL_DT_MAX_S
#define GIMBAL_IMU_GYRO_GATE 1.5f
#define GIMBAL_IMU_Q_ATT 1e-5f
#define GIMBAL_IMU_Q_BG 0.0f
#define GIMBAL_IMU_R_ACC 4e-2f
#define GIMBAL_IMU_P0_ATT 0.0f // 0 = 模块默认 1e-2
#define GIMBAL_IMU_P0_BG 0.0f  // 0 = 模块默认 1e-4
#define GIMBAL_IMU_BIAS_EST_DISABLE 1

/* IMU 大角度异常：sqrt(pitch² + roll²) > 此角度 (deg)。与底盘 app_parameter.h 同值。 */
#define IMU_TILT_ABNORMAL_DEG 45.0f
#define IMU_TILT_ABNORMAL_RAD DEG_TO_RAD(IMU_TILT_ABNORMAL_DEG)

/*============================================
 *              调试 / 标定
 *============================================*/
/* 各轴输出力矩硬上限 (Nm)：下发前夹到 ±本值，防止误改参数时某轴突然出力。
 * ⚠ 某轴要调试/整定前必须先放开它的上限，否则轴控算出来的力矩会被夹成 0（yaw 就踩过）。
 * 取 DM 扭矩量程，整定完再按需收紧。 */
#define GIMBAL_PITCHDOWN_TORQUE_MAX 10.0f
#define GIMBAL_PITCHUP_TORQUE_MAX 10.0f
#define GIMBAL_YAW_TORQUE_MAX 10.0f

/*============================================
 *              底盘（app_cmd 下发）
 *============================================*/
/* 平动速度上限 (m/s)：ch0/ch1 满舵时的底盘平动速度。
 * 本车没有速度旋钮（ch8 已作底盘驱动档），故只有这一个固定上限。
 * vx/vy 以云台/操作者坐标系下发，底盘自己读 yaw 反馈转车身系。
 * TODO 待实车整定。 */
#define chassis_translate_speed 3.0f

/* normal / hole 档底盘跟随云台的速度前馈系数（无量纲，理想值 1.0）。
 * 云台侧：w_ff = chassis_follow_ff × ω_yaw（ω_yaw 为云台 yaw 指令角速度），随帧发 w_ff；
 * 底盘侧再叠加角度跟随。
 * 注：小陀螺档的自转角速度是**底盘侧参数**（底盘按 mode 自行产生自转，cmd 的 w 给 0），
 * 故 gimbal 侧不定义 gyro 转速。
 * 前馈与跟随环必须同号，否则是在帮倒忙。 */
#define chassis_follow_ff 1.0f

/*============================================
 *              遥控输入（app_cmd）
 *============================================*/
/* SBUS 通道分配（0 基；摇杆 -1~1，三档开关 -1/0/+1，四段开关 -1/-1/3/+1/3/+1，旋钮 -1~1） */
#define SBUS_CH_CHASSIS_VY 0    // 右摇杆左右 → 底盘 vy
#define SBUS_CH_CHASSIS_VX 1    // 右摇杆前后 → 底盘 vx
#define SBUS_CH_GIMBAL_PITCH 2  // 左摇杆上下 → 云台 pitch
#define SBUS_CH_GIMBAL_YAW 3    // 左摇杆左右 → 云台 yaw
#define SBUS_CH_ENABLE 4        // 总开关：上 = 使能
#define SBUS_CH_VISION 5        // 视觉使能：上 = 允许视觉接管云台
#define SBUS_CH_MODE 6          // 状态机（三档）：过洞 / 跟随 / 小陀螺
#define SBUS_CH_FIRE 7          // 手动开火
#define SBUS_CH_CHASSIS_DRIVE 8 // 底盘驱动档（四段）：普通+额外功率 / 普通 / 自由 / 底盘失能
#define SBUS_CH_FIRE_MODE 9     // 发射模式

#define CMD_FIRE_MODE_SEG_1 (-0.75f)
#define CMD_FIRE_MODE_SEG_2 (-0.25f)
#define CMD_FIRE_MODE_SEG_3 (0.25f)
#define CMD_FIRE_MODE_SEG_4 (0.75f)

#define FRICTION_MOTOR_CAN CAN_3
#define FRICTION_MOTOR_ID 5u
#define TRIGGER_MOTOR_CAN CAN_2
#define TRIGGER_MOTOR_ID 6u
#define SHOOT_MOTOR_TIMEOUT_MS 100u
#define SHOOT_CMD_TIMEOUT_MS 10u
#define GIMBAL_CMD_TIMEOUT_MS 10u
#define CMD_FEEDBACK_TIMEOUT_MS 10u
#define HOLE_SLOWDOWN_TIMEOUT_MS 3000u
#define HOLE_POSTURE_TIMEOUT_MS 5000u
#define VISION_TIMEOUT_MS 100u

#define FRICTION_SPEED_FULL 600.0f
#define FRICTION_SPEED_HOLE_THRESHOLD 20.0f
#define FRICTION_SLOWDOWN_RATE 400.0f
#define FRICTION_SPEED_KP 0.2f
#define FRICTION_SPEED_KI 1.0f
#define FRICTION_SPEED_LPF_RC 0.005f
#define FRICTION_I_MAX 20.0f
#define FRICTION_I_LIMIT 10.0f
#define FRICTION_VARINT_A 240.0f
#define FRICTION_VARINT_B 160.0f

#define TRIGGER_FIRE_RATE_HZ 6.0f
#define TRIGGER_BURST_SHOTS 500
#define TRIGGER_TRAJ_VMAX 100.0f
#define TRIGGER_TRAJ_AMAX 1200.0f
#define TRIGGER_TRAJ_JMAX 48000.0f
#define TRIGGER_ANGLE_VMAX 150.0f
#define TRIGGER_ANGLE_KP 25.0f
#define TRIGGER_SPEED_KP 0.2f
#define TRIGGER_SPEED_KI 0.3f
#define TRIGGER_SPEED_LPF_RC 0.003f
#define TRIGGER_I_MAX 20.0f
#define TRIGGER_VARINT_A 100.0f
#define TRIGGER_VARINT_B 40.0f
#define TRIGGER_FRICTION_FF 0.24f
#define TRIGGER_FRICTION_FF_EPS 0.5f
#define TRIGGER_FRICTION_FF_STATIC 6.0f
#define TRIGGER_FRICTION_FF_STATIC_BAND 0.4f
#define TRIGGER_STUCK_CMD_BAND 5.0f
#define TRIGGER_STUCK_SPEED_BAND 0.4f
#define TRIGGER_STUCK_SPEED_RATIO 0.4f
#define TRIGGER_STUCK_CUT_A 19.0f
#define TRIGGER_STUCK_CUT_HOLD_MS 100.0f

// 摇杆死区：通道值小于该值视为 0，避免中心抖动引起缓慢漂移
#define CMD_JOYSTICK_DEADZONE (0.01f)
// 开关通道判 1 / -1 / 0 的阈值
#define CMD_SWITCH_HALF (0.5f)

/* 底盘驱动档在 ch8 上的四段分界：标准四档开关停位约 -1 / -1/3 / +1/3 / +1，
 * 依次为 普通+额外功率 / 普通 / 自由 / 底盘失能。分界取相邻停位中点 0 / ±2/3。
 * 若实车开关停位不同（例如 -1/-0.5/+0.5/+1），按实测通道值改这三个阈值即可。 */
#define CMD_CHASSIS_DRIVE_SEG_1 (-2.0f / 3.0f) // 普通+额外功率 | 普通
#define CMD_CHASSIS_DRIVE_SEG_2 (0.0f)         // 普通 | 自由
#define CMD_CHASSIS_DRIVE_SEG_3 (2.0f / 3.0f)  // 自由 | 底盘失能

/*============================================
 *              链路参数（app_cmd 通信）
 *============================================*/
/* SBUS 链路：daemon 喂狗超时 / 丢帧确认超时 (ms) */
#define SBUS_DAEMON_RELOAD_MS 100
#define SBUS_LOST_TIMEOUT_MS 1000

/* 底盘 CAN 链路（CAN2 / IDSEQ / EXT）：与底盘 app 的约定，两端必须一致。
 * 云台侧 tx = 0x100 段、rx = 0x110 段；两端 payload 均 13B → 整帧 18B（3 个 CAN 包），底盘侧对调；
 * 不得与总线上其它设备（电机 ID 等）重叠。
 * daemon：对端每 2ms 发一帧，超 10ms 判离线。 */
/* 云台↔底盘 comm 的 CAN 总线（板级枚举名，两端各一份）：
 *   新全舵实车两端都接 CAN2（云台 CAN2 ↔ 底盘 CAN2）。
 *   云台 CAN2 上还有 yaw DM4310（0x001/0x011），comm 用 0x100~0x112，ID 不冲突。
 *   若改回旧半舵接法（底盘 CAN2 ↔ 云台 CAN1），把本宏改成 CAN_1。 */
#define CHASSIS_COMM_CAN CAN_2
#define CHASSIS_COMM_TX_ID 0x100u
#define CHASSIS_COMM_RX_ID 0x110u
#define CHASSIS_COMM_CAN_TIMEOUT_MS 1u
#define CHASSIS_COMM_DAEMON_RELOAD_MS 10

#endif // !__APP_PARAMETER_H
