/**
 * @file app_shoot.c
 * @brief 发射机构：摩擦轮 + 拨盘控制
 *
 * 基础框架阶段只有入口。计划职责（参考 half_rudder_gimbal/app_shoot）：
 *   - 摩擦轮：DJI M3508 广播，速度环；
 *   - 拨盘：DJI M3508 广播，位置/速度级联 + lib_traj_jerk 整段轨迹；
 *   - 发射状态机：关 / 单发 / 三连发 / 全自动 / 停止；
 *   - 输入 cmd2shoot，输出 shoot2cmd 与两路 setref。
 */

#include "app_shoot.h"
#include "app_cfg.h"
#include "app.h"
#include "app_cmd_shoot.h"
#include "robot_def.h"

void AppShootInit(void)
{
    /* TODO: 注册摩擦轮 / 拨盘电机与控制核，初始化拨弹状态机与轨迹规划器。 */
}

void AppShootRun(float dt, uint64_t time_stamp)
{
    (void)dt;
    (void)time_stamp;
    /* TODO: 取 cmd2shoot → 发射状态机 → 摩擦轮速度环 + 拨盘轨迹 → 填 shoot2cmd。 */
}
