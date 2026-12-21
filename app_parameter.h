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
#define pitch_speed 6.0f
#define pitch_acceleration 50.0f
#define pitch_jerk 1000.0f
#define yaw_speed 6.0f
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
 *              上 Pitch、Yaw 轴控（axis_pid_lite）
 *============================================*/
#include "app_vofa_cfg.h"
#include "lib_axis_lite_def.h"
#if defined(GIMBAL_AXIS_PASSIVE_DIAG) || defined(GIMBAL_AXIS_ZERO_DIAG)
#error "Retired diagnostic build. Select an AXIS_LITE_STAGE in app_parameter.h and use the default build."
#endif
#define GIMBAL_ENABLE_RESEND_MS 100u // DM 使能命令重发周期 (ms)：电机晚于 STM 上电时也能进 MIT 模式

/* 以下只选择上 Pitch 和 Yaw 的调试路径，不控制下 Pitch 的起落和重力补偿。
 * ACTIVE 表示处于调试配置，不等于正在输出力矩。只有 02、03、06～17 占用唯一的激励轴名额。 */
#define GIMBAL_STAGE_EXCITES(stage) (AXIS_LITE_STAGE_VALID(stage) && (stage) != AXIS_LITE_STAGE_FEEDBACK_CHECK && (stage) != AXIS_LITE_STAGE_NORMAL)
#define GIMBAL_TEST_UP GIMBAL_STAGE_EXCITES(PITCHUP_AXIS_STAGE)
#define GIMBAL_TEST_YAW GIMBAL_STAGE_EXCITES(YAW_AXIS_STAGE)
#define GIMBAL_TEST_ACTIVE (PITCHUP_AXIS_STAGE != AXIS_LITE_STAGE_NORMAL || YAW_AXIS_STAGE != AXIS_LITE_STAGE_NORMAL)
/* 轴号与 VOFA 的 I19 一致：1 上 Pitch、2 Yaw；没有激励时按 VOFA_GIMBAL_AXIS 选轴。 */
#define GIMBAL_EXCITATION_AXIS (GIMBAL_TEST_UP ? 1 : GIMBAL_TEST_YAW ? 2 : 0)
#define GIMBAL_LOG_AXIS (GIMBAL_EXCITATION_AXIS ? GIMBAL_EXCITATION_AXIS : VOFA_GIMBAL_AXIS)

/* 共用时基和通信保护。上 Pitch、Yaw 分开配置轴控；下 Pitch 只使用机构参数。 */
#define GIMBAL_CTRL_DT_MAX_S 0.01f    // cmd、IMU、反馈处理和 PID 的单帧 dt 上限 (s)，实验超时另看 max_dt
#define GIMBAL_TEST_MAX_AGE_US 10000u // 每台 DM 的 CAN 反馈最大年龄 (μs)，不是 VOFA 串口间隔

/* 各轴参数含义相同，数值互不引用：
 * 重力 [Nm] = AXIS_GRAVITY × cos(实测世界系角 − GRAVITY_OFFSET [rad]) + GRAVITY_BIAS。
 * AXIS_INERTIA [kg·m²] 乘参考加速度；09 后在 AXIS_FRICTION 中填分方向摩擦参数。
 * NOTCH 的 depth_db=0 旁路；11 后再填 frequency_hz、quality 和衰减深度，sample_hz 为控制频率。
 * 正式串级 POS_KP 将位置误差变成速度，VEL_KP/KI 将速度误差变成力矩，VEL_KAW [1/s] 为饱和反算增益。
 * TEST_BASE_PID 仅 06～12 使用；integral_limit 单位 Nm，不覆盖正式 PID。
 * 15～17 可将 TEST_USE_LQR 从 0 (PID) 改为 1；TEST_LQR.gain 依次为位置、速度、位置积分增益。
 * design_dt 是设计周期 (s)，LQI 的 integral_limit 单位 rad·s。零增益仅占位，不能直接启用。
 * TEST_CONFIG 是本轴的实验保护和波形。激励超限在启动时中止，运行中合力矩另受 motor_limit 和硬上限限制。 */

/* ==================== 上 Pitch：PITCHUP_* ==================== */
#define PITCHUP_AXIS_STAGE AXIS_LITE_STAGE_GRAVITY_COARSE
#define PITCHUP_AXIS_DELAY_MS 5000u                         // 定时实验等待时间 (ms)，03 和 NORMAL 不等待
#define PITCHUP_CTRL_LPF_RC 0.004f                          // 电机速度一阶低通时间常数 (s)
#define PITCHUP_CTRL_SPEED_MA_ENABLE 1                      // 低通后再做 2 点滑动平均
#define PITCHUP_TEST_RAW_SPEED_LIMIT 6.0f                   // 原始电机速度绝对值上限 (rad/s)，未低通
#define PITCHUP_TEST_MARGIN 0.02f                           // 激励时距机械端点的最小余量 (rad)
#define GIMBAL_PITCHUP_TORQUE_MAX 10.0f                     // 电机硬上限 (Nm)，不超过 DM 量程
#define PITCHUP_TORQUE_DIRECTION LIB_MOTOR_DIRECTION_NORMAL // 只改变上 Pitch 最终下发方向，不反转已标定的编码器反馈
#define PITCHUP_NOTCH {.sample_hz = 500.0f, .depth_db = 0.0f}
#define PITCHUP_AXIS_FRICTION .friction_mode = AXIS_FRICTION_NONE
#define PITCHUP_GRAVITY_OFFSET 0.0f
#define PITCHUP_GRAVITY_BIAS 0.0f
#define PITCHUP_AXIS_GRAVITY 0.52f
#define PITCHUP_AXIS_INERTIA 0.015f
#define PITCHUP_POS_KP 30.0f
#define PITCHUP_VEL_KP 1.0f
#define PITCHUP_VEL_KI 2.0f
#define PITCHUP_VEL_KAW 2.0f
#define PITCHUP_VEL_I_LIMIT 0.25f // 积分限幅 (Nm)

#define PITCHUP_TEST_BASE_PID {.enabled = true, .position_kp = 2.0f, .velocity_kp = 0.1f, .velocity_ki = 0.0f, .integral_limit = 0.05f}
#define PITCHUP_TEST_USE_LQR 0
#define PITCHUP_TEST_LQR {.gain = {0.0f, 0.0f, 0.0f}, .design_dt = 0.002f, .integral_limit = 0.0f}
#define PITCHUP_TEST_CONFIG                                                                                                                                    \
    {                                                                                                                                                          \
        .max_dt = 0.006f,       /* 单拍实际 dt 上限 (s)，超出即中止，不是 PID 的 dt 钳位 */                                                                    \
        .motor_limit = 10.00f,  /* 实验电机力矩上限 (Nm)：启动前校验激励，运行时限制含前馈和闭环的总力矩 */                                                    \
        .duration = 60.0f,      /* 01 反馈检查时长 (s)，03 持续补重力，不计时 */                                                                               \
        .pulse_first = 1.00f,   /* 02 判向脉冲幅值 (输出侧 Nm) */                                                                                              \
        .pulse_width = 0.100f,  /* 02 向脉宽 (s)，按控制周期离散 */                                                                                            \
        .distance = 0.08f,      /* Jerk 单程有符号位移 (rad)，从本档起点出发再返回 */                                                                          \
        .vmax = 0.10f,          /* 规划最大速度 (rad/s) */                                                                                                     \
        .amax = 1.0f,           /* 规划最大加速度 (rad/s²) */                                                                                                  \
        .jmax = 12.0f,          /* 规划最大加加速度 (rad/s³) */                                                                                                \
        .dwell = 0.25f,         /* 每个往返端点的停留时间 (s) */                                                                                               \
        .preview = 0.0f,        /* 位置轨迹前馈预览 (s)，只提前摩擦和惯量，0 关闭 */                                                                           \
        .cycles = 2,            /* 每档完整往返次数，或正弦周期数 */                                                                                           \
        .levels = 3,            /* 递增档数：09 只缩放 vmax，16 同步缩放 vmax、amax 和 jmax */                                                                 \
        .velocity_sine = false, /* 14 速度环：false 用 Jerk 速度，true 用正弦轨迹速度 */                                                                       \
        .sine = {.freq = 0.5f, .amplitude = 0.03f},                                                                                                            \
        /* 13/15 及可选 14：Hz、rad；最大位移为 2 倍振幅 */ /* 11 连续扫频：Hz、Nm、总时长 s */                                                                \
        .chirp = {.start_freq = 1.0f,                                                                                                                          \
                  .end_freq = 60.0f,                                                                                                                           \
                  .amplitude_start = 0.01f,                                                                                                                    \
                  .amplitude_end = 0.01f,                                                                                                                      \
                  .duration = 10.0f}, /* 12 逐频单音：Hz、Nm，每频点持续时间及间隔为 s */                                                                      \
        .sweep = {.start_freq = 1.0f, .freq_step = 2.0f, .num_freqs = 8, .amplitude = 0.01f, .duration = 2.0f, .interval = 0.5f},                              \
    }

/* 下 Pitch 只用连杆世界角重力模型，起落和到顶控制由 app 处理。 */
#define PITCHDOWN_CTRL_LPF_RC 0.004f      // 电机速度一阶低通时间常数 (s)
#define PITCHDOWN_CTRL_SPEED_MA_ENABLE 1  // 低通后再做 2 点滑动平均
#define PITCHDOWN_RAW_SPEED_LIMIT 6.0f    // 原始电机速度绝对值上限 (rad/s)，未低通
#define GIMBAL_PITCHDOWN_TORQUE_MAX 10.0f // 电机硬上限 (Nm)，不超过 DM 量程
#define GIMBAL_PITCHDOWN_GRAVITY 2.0f     // 下连杆水平时的重力补偿 (Nm)

/* ==================== Yaw：YAW_* ==================== */
#define YAW_AXIS_STAGE AXIS_LITE_STAGE_FEEDBACK_CHECK
#define YAW_AXIS_DELAY_MS 5000u       // 定时实验等待时间 (ms)，03 和 NORMAL 不等待
#define YAW_CTRL_LPF_RC 0.004f        // 电机速度一阶低通时间常数 (s)
#define YAW_CTRL_SPEED_MA_ENABLE 1    // 低通后再做 2 点滑动平均
#define YAW_TEST_RAW_SPEED_LIMIT 6.0f // 原始电机速度绝对值上限 (rad/s)，未低通
#define GIMBAL_YAW_TORQUE_MAX 10.0f   // 电机硬上限 (Nm)，不超过 DM 量程
#define YAW_NOTCH {.sample_hz = 500.0f, .depth_db = 0.0f}
#define YAW_AXIS_FRICTION .friction_mode = AXIS_FRICTION_NONE
#define YAW_GRAVITY_OFFSET 0.0f
#define YAW_GRAVITY_BIAS 0.0f
/* Yaw 正式串级，增益含义同上 Pitch。位置误差按 2π 取最短路径。 */
#define YAW_AXIS_GRAVITY 0.0f // yaw 无重力
#define YAW_AXIS_INERTIA 0.024f
#define YAW_POS_KP 25.0f
#define YAW_VEL_KP 1.0f
#define YAW_VEL_KI 2.0f
#define YAW_VEL_KAW 2.0f
#define YAW_VEL_I_LIMIT 0.2f // 积分限幅 (Nm)

#define YAW_TEST_BASE_PID {.enabled = true, .position_kp = 2.0f, .velocity_kp = 0.1f, .velocity_ki = 0.0f, .integral_limit = 0.05f}
#define YAW_TEST_USE_LQR 0
#define YAW_TEST_LQR {.gain = {0.0f, 0.0f, 0.0f}, .design_dt = 0.002f, .integral_limit = 0.0f}
#define YAW_TEST_CONFIG                                                                                                                                        \
    {                                                                                                                                                          \
        .max_dt = 0.006f,       /* 单拍实际 dt 上限 (s)，超出即中止，不是 PID 的 dt 钳位 */                                                                    \
        .motor_limit = 1.00f,   /* 实验电机力矩上限 (Nm)：启动前校验激励，运行时限制含前馈和闭环的总力矩 */                                                    \
        .duration = 8.0f,       /* 01 反馈检查时长 (s)，03 持续补重力，不计时 */                                                                               \
        .pulse_first = 1.00f,   /* 02 判向脉冲幅值 (输出侧 Nm) */                                                                                              \
        .pulse_width = 0.100f,  /* 02 判向脉宽 (s)，按控制周期离散 */                                                                                          \
        .distance = 0.08f,      /* Jerk 单程有符号位移 (rad)，从本档起点出发再返回 */                                                                          \
        .vmax = 0.10f,          /* 规划最大速度 (rad/s) */                                                                                                     \
        .amax = 1.0f,           /* 规划最大加速度 (rad/s²) */                                                                                                  \
        .jmax = 12.0f,          /* 规划最大加加速度 (rad/s³) */                                                                                                \
        .dwell = 0.25f,         /* 每个往返端点的停留时间 (s) */                                                                                               \
        .preview = 0.0f,        /* 位置轨迹前馈预览 (s)，只提前摩擦和惯量，0 关闭 */                                                                           \
        .cycles = 2,            /* 每档完整往返次数，或正弦周期数 */                                                                                           \
        .levels = 3,            /* 递增档数：09 只缩放 vmax，16 同步缩放 vmax、amax 和 jmax */                                                                 \
        .velocity_sine = false, /* 14 速度环：false 用 Jerk 速度，true 用正弦轨迹速度 */                                                                       \
        .sine = {.freq = 0.5f, .amplitude = 0.03f},                                                                                                            \
        /* 13/15 及可选 14：Hz、rad；最大位移为 2 倍振幅 */ /* 11 连续扫频：Hz、Nm、总时长 s */                                                                \
        .chirp = {.start_freq = 1.0f,                                                                                                                          \
                  .end_freq = 60.0f,                                                                                                                           \
                  .amplitude_start = 0.01f,                                                                                                                    \
                  .amplitude_end = 0.01f,                                                                                                                      \
                  .duration = 10.0f}, /* 12 逐频单音：Hz、Nm，每频点持续时间及间隔为 s */                                                                      \
        .sweep = {.start_freq = 1.0f, .freq_step = 2.0f, .num_freqs = 8, .amplitude = 0.01f, .duration = 2.0f, .interval = 0.5f},                              \
    }

/* app 层下 pitch 机构控制：
 *   上升/下降速度环增益 (Nm/(rad/s))、直立时固定偏置 (Nm) */
/* 直立偏置的施加判据：**只看编码器关节角**（不用含 IMU 的世界系角），
 * 下 pitch 进入 pitchdown_position_max 的这个窗口内就叠加 GIMBAL_PITCHDOWN_TORQUE_BIAS。 */
#define GIMBAL_PITCHDOWN_BIAS_BAND DEG_TO_RAD(5) // 判"到顶"的编码器窗口 (rad)
#define GIMBAL_PITCHDOWN_VEL_KV 1.5f             // 速度环增益（立起中 v_ref=+SLEW，驱动位置增大）
#define GIMBAL_PITCHDOWN_TORQUE_BIAS 2.0f        // 直立时叠加，补偿重力前馈残差
/* 姿态过渡角速度 (rad/s)：下 pitch 的速度环给定；上 pitch 位置设定的限速与前馈 */
#define GIMBAL_POSTURE_SLEW_RATE 2.0f

/*============================================
 *              云台姿态过渡 / app 层附加力矩
 *============================================*/
/* 到位判据：下 pitch 距端点的距离 (rad)。立起端紧一点，倒下端松一点
 * （倒下由速度环驱动，到位后卸力）。 */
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

/* 预处理/ESKF：参数含义见 drvlib_bmi088_kalman_eskf.h；p0_* 的 0 表示用模块缺省 */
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

/* 1 = ESKF 写 CH1~CH19 标定数据（传感器系 gyro/acc、温度、生效零偏、四元数），
 *     不自己发帧，由 app 末尾统一 VofaSend；0 = 不写。只用于静止/自热标定，平时保持 0。
 * ⚠ 打开时 VOFA_GIMBAL_AXIS 必须设 0（yaw 轴控基础块也写 CH1~CH12），否则通道冲突。 */
#define GIMBAL_IMU_VOFA_ENABLE 0

#if ((VOFA_GIMBAL_AXIS != 0) + GIMBAL_IMU_VOFA_ENABLE + VOFA_SHOOT_DIAG) > 1
#error "VOFA: axis, IMU and shoot diagnostics require exclusive access"
#endif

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
