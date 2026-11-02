/**
 * @file app_gimbal.c
 * @brief 云台控制：三轴电机、BMI088 姿态、云台状态机
 *
 * 基础框架阶段只有入口。计划职责（参考 half_rudder_gimbal/app_gimbal）：
 *   - 电机：下 pitch（DM）、上 pitch（DM）、yaw（RS），经 drvlib_motor 做级联控制；
 *   - 姿态：drvlib_bmi088_kalman（BMI088 通信 + 线性卡尔曼 + 离线标定参数）；
 *   - 状态机：失能 / 立起中 / 直立 / 倒下中 / 倒下，向 cmd 回传实际姿态；
 *   - 输入 cmd2gimbal，输出 gimbal2cmd 与三轴 setref。
 */

#include "app_gimbal.h"
#include "app_cfg.h"
#include "app.h"
#include "app_cmd_gimbal.h"
#include "robot_def.h"

void AppGimbalInit(void)
{
    /* TODO: 注册 DM / RS 电机、BMI088、控制核实例，初始化云台状态机。 */
}

void AppGimbalRun(float dt, uint64_t time_stamp)
{
    (void)dt;
    (void)time_stamp;
    /* TODO: 取 cmd2gimbal → 云台状态机 → 三轴控制 → 填 gimbal2cmd。 */
}
