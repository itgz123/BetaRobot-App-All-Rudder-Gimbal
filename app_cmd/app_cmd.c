/**
 * @file app_cmd.c
 * @brief 指令层：把遥控器 / 视觉 / 底盘反馈翻译成 gimbal、shoot、chassis 的指令
 *
 * 基础框架阶段只有入口，具体逻辑待实现（参考 half_rudder_gimbal/app_cmd/app_cmd.c）。
 *
 * 计划职责：
 *   - 注册 SBUS/DBUS、视觉（USB_SIMPLE / PROTO_VISUAL）、底盘-云台 CAN（IDSEQ / PROTO_EXT）；
 *   - 每个周期把输入源统一成归一化通道 + 状态开关；
 *   - 解出 robot_mode / fire_mode，填 cmd2gimbal_data_t、cmd2shoot_data_t、gimbal2chassis_data_t；
 *   - 读取 gimbal2cmd / shoot2cmd / chassis2gimbal 反馈，做视觉回传与故障处理。
 */

#include "app_cmd.h"
#include "app_cfg.h"

void AppCmdInit(void)
{
    /* TODO: 注册遥控器 / 视觉 / 底盘通信实例，初始化本模块状态与规划器。 */
}

void AppCmdRun(float dt, uint64_t time_stamp)
{
    (void)dt;
    (void)time_stamp;
    /* TODO: 读取输入 → 解算 robot_mode / fire_mode → 下发各条链路指令。 */
}
