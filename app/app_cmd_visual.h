#ifndef __APP_CMD_VISUAL_H
#define __APP_CMD_VISUAL_H

#include <stddef.h>
#include <stdint.h>

/*============================================
 *   视觉电脑通信：业务数据结构
 *   线协议后端在 app_comm_proto_visual/app_proto_visual.h（PROTO_VISUAL，仅编解码）。
 *   本文件只管"帧里装什么"，与线协议的字节布局强绑定，改字段须与视觉端同步。
 *============================================*/

/* 视觉帧命令字（帧首字节；随帧传递供业务识别方向，不再用于帧定界） */
typedef enum : uint8_t
{
    VISUAL_CMD_RX = 0x01, /* 接收帧（视觉→板）首字节 */
    VISUAL_CMD_TX = 0x02, /* 发送帧（板→视觉）首字节 */
} vision_cmd_e;

/* 工作模式（发给视觉，对齐原项目 Work_Mode_e） */
typedef enum : uint8_t
{
    vision_mode_idle_e = 0,       /* 空闲 */
    vision_mode_auto_aim_e = 1,   /* 自动瞄准 */
    vision_mode_small_buff_e = 2, /* 小能量机关 */
    vision_mode_big_buff_e = 3,   /* 大能量机关 */
} vision_mode_e;

/* 敌方/瞄准颜色（对齐视觉端协议：0 red / 1 blue） */
typedef enum : uint8_t
{
    enemy_red_e = 0,  /* 红方 */
    enemy_blue_e = 1, /* 蓝方 */
} enemy_color_e;

/* 视觉目标是否出现 */
typedef enum : uint8_t
{
    vision_not_appear_e = 0,
    vision_appear_e = 1,
} vision_appear_state;

/*============================================
 *            视觉通信协议数据结构
 *   （与线协议字节对齐：payload 即帧去 CRC16 的完整字节，
 *    packed 无 padding，memcpy 到结构体即得业务字段）
 *============================================*/
#pragma pack(push, 1)

/* 接收帧（视觉→板）：payload 48B，线协议帧 = 结构体 + CRC16(2B) = 50B。 */
typedef struct
{
    vision_cmd_e cmd_ID;        /* 帧定界命令字（= VISUAL_CMD_RX） */
    uint32_t time_stamp;        /* 时间戳 ms */
    vision_appear_state appear; /* 目标是否出现 */
    uint8_t shoot_rate_u8;
    /* 单位约定：yaw/pitch_base_relative/target_yaw/target_pitch_base_relative 为 deg；
     * v_yaw/v_pitch_base_relative 为 rad/s；a_yaw/a_pitch_base_relative 为 rad/s² */
    float yaw;                        /* 视觉给出的世界系 yaw（deg） */
    float pitch_base_relative;        /* 世界系 pitch（deg，向上为负） */
    float target_yaw;                 /* 视觉预测的目标世界系 yaw（deg） */
    float target_pitch_base_relative; /* 视觉预测的目标总体 pitch（deg） */
    float shoot;
    float shoot_rate;
    float v_yaw;                 /* yaw 角速度前馈（rad/s） */
    float v_pitch_base_relative; /* 世界系 pitch 角速度前馈（rad/s，向上为正） */
    float a_yaw;                 /* yaw 角加速度前馈（rad/s²） */
    float a_pitch_base_relative; /* 世界系 pitch 角加速度前馈（rad/s²，向上为正） */
    enemy_color_e detect_color;  /* 检测到的敌方颜色 */
} vision_recv_t;

static_assert(offsetof(vision_recv_t, appear) == 5);
static_assert(offsetof(vision_recv_t, shoot_rate_u8) == 6);
static_assert(offsetof(vision_recv_t, shoot) == 23);
static_assert(offsetof(vision_recv_t, shoot_rate) == 27);

/* 发送帧（板→视觉）：payload 55B，线协议帧 = 结构体 + CRC16(2B) = 57B。 */
typedef struct
{
    vision_cmd_e cmd_ID; /* 帧定界命令字（= VISUAL_CMD_TX） */
    uint32_t time_stamp; /* 时间戳 ms */
    vision_mode_e mode;  /* 工作模式 */
    /* 单位约定：yaw/pitch_base_relative/pitch_down/roll 为 deg；
     * yaw_vel/pitch_base_relative_vel/roll_vel 为 rad/s；
     * v_x/v_y/v_z、bullet_speed 为 m/s */
    float yaw;                     /* 发给视觉的世界系 yaw（deg） */
    float pitch_base_relative;     /* 世界系 pitch（deg，向上为负） */
    float pitch_down;              /* 下 pitch 机构位姿角（deg） */
    float roll;                    /* 车体/IMU roll（deg） */
    float yaw_vel;                 /* yaw 角速度（rad/s） */
    float pitch_base_relative_vel; /* 世界系 pitch 角速度（rad/s，向上为正） */
    float roll_vel;                /* 车体 roll 角速度（rad/s） */
    float v_x;                     /* 车体 x 速度（m/s） */
    float v_y;                     /* 车体 y 速度（m/s） */
    float v_z;                     /* 车体 z 速度（m/s） */
    float bullet_speed;            /* 弹速（m/s） */
    uint32_t bullet_count;         /* 弹量 */
    enemy_color_e aim_color;       /* 瞄准敌方颜色 */
} vision_send_t;

#pragma pack(pop)

#endif // !__APP_CMD_VISUAL_H
