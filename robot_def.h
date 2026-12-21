/**
 * @file robot_def.h
 * @brief all_rudder_gimbal 的**机械 / 硬件常数** —— 换机构、换遥控器才改的量。
 *
 * 本文件只放"由机械结构或硬件接线决定"的常数（坐标系约定、关节限位、零位偏置、
 * 遥控器通道标定…）。
 * ⚠ 实机整定出来的**控制参数**（速度、加速度、前馈系数、死区、开关阈值、链路超时…）
 *    不在这里，在 app_parameter.h —— 那些是"调车才改"的量。
 */

#ifndef __ROBOT_DEF_H
#define __ROBOT_DEF_H

#include "lib_math.h"

// 坐标系定义：前x左y上z
// yaw轴逆时针为正
// 2个pitch向上为正
// 下pitch最低角度：34.053°
// 下pitch机械限位可动范围（= 关节行程 × 传动比，见 pitchdown_link_angle_scale）：77.619°
// 下pitch最高角度：111.672°

/*============ 反馈方向（实测，三轴 lib_motor 的 feedback_direction 均为 NORMAL）============
 *   yaw       ：俯视逆时针转 → 位置增加、速度 > 0
 *   pitchdown ：倒下 → 直立，位置增加、速度 > 0
 *   pitchup   ：抬起，位置增加、速度 > 0 */

/*============================================
 *              遥控器硬件标定
 *============================================*/
/* 我们的 flysky 遥控参数：SBUS 原始通道值范围（换遥控器 / 重新校准时改这里） */
#define FS_SBUS_CH_MIN 240
#define FS_SBUS_CH_MAX 1807
#define FS_SBUS_CH_CENTER 1024

#define TRIGGER_PADDLE_HOLES 12
#define TRIGGER_GEAR_RATIO ((268.0f / 17.0f) / (38.0f / 62.0f))
#define TRIGGER_STEP_RAD (M_2PI * TRIGGER_GEAR_RATIO / TRIGGER_PADDLE_HOLES)

/*============================================
 *              云台机械限位 (rad)
 *============================================*/
// gimbal限位(rad)
#define pitchup_position_3 2.740f // 下pitch直立，上pitch最大仰角
#define pitchup_position_2 2.218f // 下pitch直立，上pitch水平（上 pitch 的零点）
#define pitchup_position_1 2.000f // 下pitch直立，上pitch最大俯角
// #define pitchup_position_0 // 下pitch倒下，上pitch水平
/* pitchup_position_0（下 pitch 倒下 + 上 pitch 水平）是冗余的：
 * 上 pitch 编码器读数里带着下 pitch 的转角，所以 U0 = U2 − 下 pitch 行程；
 * 由上面的 U2 和下 pitch 两个端点自动推出，不再单独标定。
 * 这 4 个上 pitch 读数只有 3 个自由度，保留 U1/U2/U3 三个独立量即可。
 * 原实测 1.1786 与推导值 U2 − 行程 = 1.2189 差 2.3°，以 3 个独立量为准。 */

/*============================================
 *          下 pitch 标定（只改下面两个数）
 *============================================*/
/* 下 pitch 电机在**直立 / 倒下**两个机械端点时的 DM 单圈位置读数（±π）。
 * 机械重装后实测：直立 -2.5546 / 倒下 2.7295。
 * ⚠ 两个读数可能跨过 +π（本例：倒下 2.7295 → +π → -π → 直立 -2.5546），
 *   行程 = wrap_pi(直立 - 倒下) = 0.999085 rad (57.24°)，不能直接相减。
 *   下面的推导宏自动处理回绕，以后换机构/重装只改这两个数即可。 */
#define pitchdown_encoder_stand (-2.5546f) // 直立端点的电机单圈读数
#define pitchdown_encoder_lye 2.7295f      // 倒下端点的电机单圈读数

/* 下 pitch 控制坐标 = 相对倒下端的行程（0 = 倒下，+ = 立起），由上面两个读数自动推出：
 *   行程 = wrap_pi(stand - lye)
 *   平移 = -lye（app 侧 lib_motor 的 position_offset 直接用 pitchdown_encoder_lye）
 * 行程 < π，所以两读数最多相差一个整圈；下面在编译期折回，不在控制环里调 fmod。
 * ROBOT_WRAP_PI 是通用的短弧折回宏（[-2π,2π] 内的差值折到 [-π,π]）。 */
#define ROBOT_WRAP_PI(x) (((x) > M_PI) ? ((x) - M_2PI) : (((x) < -M_PI) ? ((x) + M_2PI) : (x)))
#define pitchdown_position_min 0.0f
#define pitchdown_position_max ROBOT_WRAP_PI(pitchdown_encoder_stand - pitchdown_encoder_lye)

/* 下 pitch **连杆在世界系的角度**（基座水平时，rad，水平 = 0）：
 *   最低点（pitchdown_position_min 处）= 34.053°；
 *   最高点 = 最低点 + 关节行程（上面的 pitchdown_position_max）。
 * 重力前馈用它算 cos（电机零位坐标的 cos 不对），基座倾斜时再扣基座 pitch。
 * ⚠ mysterious_offset 是旧机构整定值，机械重装后若要精确前馈需重新辨识；
 *   本轮的 2π 修正不影响它（cos 以 2π 为周期）。 */
#define pitchdown_link_angle_min (DEG_TO_RAD(34.053f) + pitchdown_link_angle_mysterious_offset) // 34.053°
#define pitchdown_link_angle_mysterious_offset (-0.2882f)
#define pitchdown_link_angle_max (pitchdown_link_angle_min + (pitchdown_position_max - pitchdown_position_min))

/* 上 pitch 关节限位，**相对云台基座**：p 向上为正，0 = 上 pitch 水平。
 * p 直接由编码器算：p = (u - U2) - (d - Dmin) + (Dmax - Dmin)，见 app_gimbal.c；
 * U0 已由 U2 − 下 pitch 行程推出，公式里不再出现。
 * 机械限位本来就是相对基座的，世界系 / cmd 的目标必须先在 gimbal 侧扣掉基座倾角再限幅。 */
#define PITCH_POS_LIMIT_MIN (pitchup_position_1 - pitchup_position_2) // 最大俯角（负）
#define PITCH_POS_LIMIT_MAX (pitchup_position_3 - pitchup_position_2) // 最大仰角（正）

/*============================================
 *              云台其它机械常数
 *============================================*/
/* 上 Pitch、Yaw 减速比（电机:输出）。DM4310/4310P 直驱 = 1；
 * 经同步带 / 减速器时改这里（改了要重新标定 app_parameter.h 里的轴参数）。 */
#define PITCHUP_AXIS_GEAR_RATIO 1.0f
#define YAW_AXIS_GEAR_RATIO 1.0f

/* ---- IMU 安装（机械结构/标定结果，直接给数值）----
 * IMU 相对基座 = 绕基座 z 轴 90° + 绕 pitch 轴（基座 y）18.11°。
 * 三个方向是 **IMU 的 x/y/z 轴在基座系的方向**（lib_imu_preproc 的配置口径，
 * 也就是基座→IMU 矩阵的三行 / IMU→基座矩阵的三列）。
 * 标定来源：标定模式 VOFA（静止 + 绕 yaw 轴旋转），工具见 lib/lib_imu_preproc/tools/。 */
#define GIMBAL_IMU_AXIS_X {0.0f, 1.0f, 0.0f}
#define GIMBAL_IMU_AXIS_Y {-0.95047f, 0.0f, 0.31083f}
#define GIMBAL_IMU_AXIS_Z {0.31083f, 0.0f, 0.95047f}

/*============================================
 *     yaw 过洞限位 / 机械零位（只改下面两个数）
 *============================================*/
/* 过洞时 yaw 轴能到达的左右最远位置，填 **yaw 电机单圈编码器读数**（±π）：
 *   1. 下 pitch 放到倒下位（过洞姿态），手动把 yaw 往左/右转到最远；
 *   2. 读 yaw 电机单圈位置，写入下面两个宏（max = 正方向端，min = 负方向端）。
 * 两个读数跨 ±π 也可以（跨度 ≤60°）：下面的 ROBOT_WRAP_PI 按短弧自动归一化。
 * 中点 = 两读数的中点，就是“对正/前进”的编码器值：
 *   θ = wrap(yaw 实测关节角 − chassis_gimbal_offset) = 0 即对正；
 *   底盘侧用同样的两个读数推导 YAW_HOLE_MID（底盘 robot_def.h 只保留两个读数和中点，
 *   不复制 span/限位宏）。
 *
 * 换标定只改**两处**同样的两个 #define：本文件（gimbal）和底盘 robot_def.h；
 * 中点 / 限位 / chassis_gimbal_offset 自动变。 */
#define yaw_hole_encoder_max (-2.28993287f) // 过洞右（正）最远单圈读数
#define yaw_hole_encoder_min (-2.72376823f) // 过洞左（负）最远单圈读数

/* 自动推导（不要手改）：
 *   span  = wrap_pi(max - min)                过洞总跨度（≤60°）
 *   mid   = wrap_pi(min + span/2)             对正/跟随中点（yaw 零点）
 *   half  = |span|/2                          中点到最远端的半宽
 *   限位  = ±half / YAW_HOLE_LIMIT_DIV
 *   YAW_HOLE_LIMIT_DIV=2 时是 ±|span|/4（原来的“半宽再取一半”）；同步带传动有柔性，
 *   实际关节会超调，现改成 4（±|span|/8）提高容错；若觉得太紧可改成 3（±|span|/6）。
 *   当前标定值：half≈0.21692 rad，limit≈±0.05423 rad（约 ±3.11°）。 */
#define YAW_HOLE_LIMIT_DIV 4.0f
#define YAW_HOLE_SPAN ROBOT_WRAP_PI(yaw_hole_encoder_max - yaw_hole_encoder_min)
#define YAW_HOLE_MID ROBOT_WRAP_PI(yaw_hole_encoder_min + 0.5f * YAW_HOLE_SPAN)
#define YAW_HOLE_HALF (0.5f * ((YAW_HOLE_SPAN >= 0.0f) ? YAW_HOLE_SPAN : -YAW_HOLE_SPAN))
#define YAW_HOLE_LIMIT_MAX (YAW_HOLE_HALF / YAW_HOLE_LIMIT_DIV)
#define YAW_HOLE_LIMIT_MIN (-YAW_HOLE_LIMIT_MAX)

/* 云台/底盘共用的 yaw 机械零位偏置（底盘侧 robot_def.h 需同步成同一个中点）。 */
#define chassis_gimbal_offset YAW_HOLE_MID

/* TODO 待定：yaw 滑环允许圈数（若需要限制）。 */

#endif // !__ROBOT_DEF_H
