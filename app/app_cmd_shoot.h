#ifndef __APP_CMD_SHOOT_H
#define __APP_CMD_SHOOT_H

#include <stdint.h>

#include "bsp_freertos.h" /* QueueHandle_t */

/*============================================
 *              队列句柄外部声明
 *============================================*/
extern QueueHandle_t cmd2shoot_queue_handle;
extern QueueHandle_t shoot2cmd_queue_handle;

/*============================================
 *              枚举
 *============================================*/
/* 发射模式（遥控档位 → cmd → shoot）：关 / 单发 / 三连发 / 全自动 */
typedef enum : uint8_t
{
    FIRE_MODE_OFF_e = 0,        // 关
    FIRE_MODE_SINGLE_e = 1,     // 单发
    FIRE_MODE_TRIPLE_e = 2,     // 三连发
    FIRE_MODE_AUTO_e = 3,       // 全自动
    FIRE_MODE_EJECT_BULLET = 4, // 退弹
} fire_mode_e;

/*============================================
 *              结构体
 *   cmd → shoot / shoot → cmd 均为板上队列，不上线，无需字节对齐。
 *============================================*/
typedef struct
{
    uint8_t enable;        // 摩擦轮使能：1=使能（满速转）、0=失能（直接给 0 电流）
    fire_mode_e fire_mode; // 发射模式
    float fire_rate;       // 射频 (发/s)

    /* 裁判系统校准量：cmd 收到裁判消息后原样下传，shoot 侧拿去校正本地弹道/热量模型 */
    float referee_heat;                 // 裁判系统枪口热量
    uint64_t referee_heat_timestamp_us; // 该热量消息的到达时间戳 (us，DWT 时间轴)
    float referee_bullet_speed;         // 裁判系统测得弹速 (m/s)
} cmd2shoot_data_t;

typedef struct
{
    float remaining_heat;   // 剩余枪口热量
    uint32_t bullets_fired; // 累计发弹数 (发)
} shoot2cmd_data_t;

#endif // !__APP_CMD_SHOOT_H
