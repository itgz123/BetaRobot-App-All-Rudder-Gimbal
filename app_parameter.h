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

/*============================================
 *              云台（app_cmd 规划 / app_gimbal 执行）
 *============================================*/
/* 规划器速度/加速度上限 (rad/s, rad/s²)：摇杆满舵对应的云台目标速度与加减速。
 * TODO 数值是 half_rudder_gimbal 的整定起点，待全舵云台实车整定。 */
#define pitch_speed 3.0f
#define pitch_acceleration 10.0f
#define yaw_speed 3.0f
#define yaw_acceleration 10.0f

/*============================================
 *              底盘（app_cmd 下发）
 *============================================*/
/* 平动速度上限 (m/s)：ch0/ch1 满舵时的底盘平动速度。
 * 本车没有速度旋钮（ch8 已作底盘驱动档），故只有这一个固定上限。
 * TODO 待实车整定。 */
#define chassis_translate_speed 3.0f

/* normal / hole 档底盘跟随云台的速度前馈系数（无量纲，理想值 1.0）。
 * 云台侧：w_ff = chassis_follow_ff × ω_yaw（ω_yaw 为云台 yaw 指令角速度），随帧发 w_ff；
 * 底盘侧再叠加角度跟随。
 * 注：小陀螺档的自转角速度是**底盘侧参数**（底盘按 mode 自行产生自转，cmd 的 w 给 0），
 * 故 gimbal 侧不定义 gyro 转速。
 * 前馈与跟随环必须同号，否则是在帮倒忙。 */
#define chassis_follow_ff 1.0f

/* 摇杆向量旋转的执行延迟补偿时间 T (s)：
 *     theta_vec = wrap(θ − chassis_vec_theta_delay_s × w_底盘实测)
 * 0 = 关闭补偿。TODO 待实车标定。 */
#define chassis_vec_theta_delay_s 0.0f

/*============================================
 *              遥控输入（app_cmd）
 *============================================*/
/* SBUS 通道分配（0 基；摇杆 -1~1，三档开关 -1/0/+1，四段开关 -1/-1/3/+1/3/+1，旋钮 -1~1）
 * 通道功能见 app_cmd.md。本阶段只用到 ch0~4、ch6、ch8：
 *   ch5（视觉使能）、ch7（开火）、ch9（开火模式）随视觉 / shoot 链路一起接入。 */
#define SBUS_CH_CHASSIS_VY 0    // 右摇杆左右 → 底盘 vy
#define SBUS_CH_CHASSIS_VX 1    // 右摇杆前后 → 底盘 vx
#define SBUS_CH_GIMBAL_PITCH 2  // 左摇杆上下 → 云台 pitch
#define SBUS_CH_GIMBAL_YAW 3    // 左摇杆左右 → 云台 yaw
#define SBUS_CH_ENABLE 4        // 总开关：上 = 使能
#define SBUS_CH_VISION 5        // 视觉使能：上 = 允许视觉接管云台（本阶段未接线）
#define SBUS_CH_MODE 6          // 状态机（三档）：过洞 / 跟随 / 小陀螺
#define SBUS_CH_FIRE 7          // 开火总闸（本阶段未接线）
#define SBUS_CH_CHASSIS_DRIVE 8 // 底盘驱动档（四段）：普通+额外功率 / 普通 / 自由 / 底盘失能
#define SBUS_CH_FIRE_MODE 9     // 发射模式（本阶段未接线）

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

/* 底盘 CAN 链路（CAN1 / IDSEQ / EXT）：与底盘 app 的约定，两端必须一致。
 * 云台侧 tx = 0x100 段（14B payload → 整帧 19B，3 个 CAN 包 0x100~0x102），
 *        rx = 0x110 段（12B payload → 整帧 17B，3 个 CAN 包 0x110~0x112），底盘侧对调；
 * 不得与总线上其它设备（电机 ID 等）重叠。
 * daemon：对端每 2ms 发一帧，超 10ms 判离线。 */
#define CHASSIS_COMM_TX_ID 0x100u
#define CHASSIS_COMM_RX_ID 0x110u
#define CHASSIS_COMM_CAN_TIMEOUT_MS 1u
#define CHASSIS_COMM_DAEMON_RELOAD_MS 10

#endif // !__APP_PARAMETER_H
