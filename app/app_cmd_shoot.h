#ifndef __APP_CMD_SHOOT_H
#define __APP_CMD_SHOOT_H

#include <stdint.h>
#include "app_vofa_cfg.h"

/*============================================
 *              枚举
 *============================================*/
/* 发射模式（遥控档位 → cmd → shoot）：关 / 单发 / 三连发 / 全自动 / 退弹 */
typedef enum : uint8_t
{
    FIRE_MODE_OFF_e = 0,        // 关
    FIRE_MODE_SINGLE_e = 1,     // 单发
    FIRE_MODE_TRIPLE_e = 2,     // 三连发
    FIRE_MODE_AUTO_e = 3,       // 全自动
    FIRE_MODE_EJECT_BULLET = 4, // 退弹
} fire_mode_e;

typedef enum : uint8_t
{
    FRICTION_DISABLED = 0,
    FRICTION_SPIN,
    FRICTION_SLOWDOWN,
} friction_mode_e;

/*============================================
 *              结构体
 *   cmd → shoot / shoot → cmd 均为板上队列，不上线，无需字节对齐。
 *============================================*/
typedef struct
{
    friction_mode_e friction_mode;
    uint8_t visual_control;
    uint8_t request_released;
    uint32_t request_id;
    uint64_t timestamp_ms;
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
    uint8_t friction_speed_low;
    uint8_t trigger_ready;
    uint64_t friction_timestamp_ms;
    uint64_t timestamp_ms;
#if VOFA_SHOOT_DIAG
    uint32_t consumed_id;
    uint32_t execution_flags;
    uint32_t jam_count;
    float trigger_velocity;
    float trigger_speed;
    float trigger_ref;
    float trigger_current;
    float friction_speed;
#endif
} shoot2cmd_data_t;

#endif // !__APP_CMD_SHOOT_H
