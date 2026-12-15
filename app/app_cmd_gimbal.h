#ifndef __APP_CMD_GIMBAL_H
#define __APP_CMD_GIMBAL_H

#include "bsp_freertos.h" /* QueueHandle_t */

/*============================================
 *              队列句柄外部声明
 *============================================*/
extern QueueHandle_t gimbal2cmd_queue_handle;
extern QueueHandle_t cmd2gimbal_queue_handle;

/*============================================
 *              枚举
 *============================================*/
/* 云台状态机所处状态（gimbal → cmd 反馈）：报的是**机构实际姿态**，不是 cmd 下发的档位。 */
typedef enum : uint8_t
{
    GIMBAL_STATE_DISABLE_e = 0, // 失能
    GIMBAL_STATE_RISING_e = 1,  // 立起中（目标直立、机构还没抬到位）
    GIMBAL_STATE_STAND_e = 2,   // 直立
    GIMBAL_STATE_FALLING_e = 3, // 倒下中（目标倒下、机构还没落到位）
    GIMBAL_STATE_LYING_e = 4,   // 倒下
} gimbal_state_e;
/* 云台 IMU 安全状态（gimbal → cmd 反馈）：目前正常 / 大角度异常，后续悬空等状态可扩展。 */
typedef enum : uint8_t
{
    GIMBAL_SAFETY_STATE_NORMAL = 0,               // 正常
    GIMBAL_SAFETY_STATE_LARGE_ANGLE_ABNORMAL = 1, // 云台基座坐标系 IMU pitch/roll 大角度异常（含 IMU 无效）
} gimbal_safety_state_e;
typedef enum : uint8_t
{
    GIMBAL_MODE_STOP = 0,
    GIMBAL_MODE_STAND,
    GIMBAL_MODE_HOLE,
} gimbal_mode;
/*============================================
 *              结构体
 *============================================*/
/* 云台→cmd 反馈（队列，不上线，无需字节对齐）。
 * yaw 有两套反馈，坐标系不同，别混用：
 *   yaw_position / yaw_vel —— IMU 世界系航向（rad, rad/s）
 *   yaw_motor_*            —— yaw 电机编码器的关节角/角速度（云台相对底盘）
 * pitch 与 cmd2gimbal 的 pitch_x 同坐标系：**向上为正，0 = 世界水平**（正 = 抬升）。 */
typedef struct
{
    gimbal_state_e state;      // 云台实际姿态
    float pitch_position;      // 上pitch世界系指向 (rad)，向上为正（0 = 世界水平）
    float pitch_vel;           // 上pitch世界系角速度 (rad/s)，向上为正
    float yaw_position;        // yaw轴当前世界系航向 (rad)
    float yaw_vel;             // yaw轴当前世界系航向角速度 (rad/s)
    float pitch_down_position; // 下pitch相对倒下端的行程 (rad)，0 = 倒下
    float yaw_motor_position;  // yaw电机编码器关节角 (rad)，云台相对底盘
    float yaw_motor_vel;       // yaw电机编码器角速度 (rad/s)
    uint8_t safety_state;      // gimbal_safety_state：云台 IMU 安全状态（0 正常 / 1 大角度异常）
} gimbal2cmd_data_t;

typedef struct
{
    gimbal_mode mode; // 状态机
    float pitch_x;    // 上pitch设定位置 (rad)，向上为正（0 = 世界水平）
    float pitch_v;    // 上pitch设定速度 (rad/s)，向上为正
    float pitch_a;    // 上pitch设定加速度 (rad/s²)，向上为正
    float yaw_x;      // yaw轴设定位置 (rad，世界系；过洞时已在 cmd 限幅)
    float yaw_v;      // yaw轴设定速度 (rad/s，世界系)
    float yaw_a;      // yaw轴设定加速度 (rad/s²，世界系)
} cmd2gimbal_data_t;

#endif // !__APP_CMD_GIMBAL_H
