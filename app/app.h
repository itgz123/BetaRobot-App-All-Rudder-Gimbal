#ifndef __APP_H
#define __APP_H

#include "bsp_freertos.h"
#include "drv_buzzer_simple.h"

/*============================================
 *              任务创建函数
 *============================================*/
void function_in_main_c(void);
extern BuzzerInstance g_buzzer;
extern QueueHandle_t cmd2gimbal_queue_handle;
extern QueueHandle_t gimbal2cmd_queue_handle;
extern QueueHandle_t cmd2shoot_queue_handle;
extern QueueHandle_t shoot2cmd_queue_handle;

/*============================================
 *              链路接口（按需 include）
 *   队列句柄由本文件统一声明，各条链路的数据结构
 *   分列于同目录 app_cmd_<对端>.h，用到的 .c 自己 include：
 *     app_cmd_gimbal.h   cmd  ↔ gimbal（队列，板上）
 *     app_cmd_shoot.h    cmd  ↔ shoot （队列，板上）
 *     app_cmd_visual.h   cmd  ↔ 视觉电脑（线协议）
 *     app_cmd_chassis.h  云台 ↔ 底盘（CAN 线协议，两端定义须对齐）
 *============================================*/

#endif // !__APP_H
