#ifndef __APP_CMD_CHASSIS_H
#define __APP_CMD_CHASSIS_H

#include "app.h"

/*============================================
 *            底盘-云台 CAN 通信数据结构
 *   （CAN1 / idseq / PROTO_EXT：payload 即业务结构体，先过扩展汉明码再算 CRC，
 *   线上帧 = [0xA5][seq][汉明编码区 E][CRC8][0x5A]，N = sizeof(结构体)）
 *============================================*/
#pragma pack(push, 1)
/* 云台→底盘（14B）与底盘→云台（12B）各一结构体；两端定义须字节对齐
 * （COMM_DEF 内 _Static_assert 校验 sizeof == 约定线长）。
 * 本板（云台）在 app_cmd.c 收发包，对端定义见 app/all_rudder_chassis/app/app.h。 */
// 方向定义：vx>0 前；vy>0 左；w>0 俯视逆时针（底盘侧实车已核对：w>0 确实逆时针）
typedef enum : uint8_t
{
    CHASSIS_MODE_STOP = 0,
    CHASSIS_MODE_NORMAL = 1,
    CHASSIS_MODE_GYRO = 2,
    CHASSIS_MODE_HOLE = 3,
    /* 自由驱动（云台 ch8 第三段）：底盘照常 RUN，但不跟随云台 ——
     * vx/vy 仍是云台/操作者坐标系（底盘自己转车身系），w 下发 0，
     * 底盘侧按本 mode 关闭角度跟随（不主动转车身）。
     * 注：本车**底盘自己转**（自转/跟随都是底盘自己的事），云台帧里不带目标角。
     * ⚠ 跨板枚举值，底盘侧的 chassis_mode 必须保持相同的取值顺序。 */
    CHASSIS_MODE_FREE = 4,
} chassis_mode;

typedef struct
{
    chassis_mode enabled;
    // 设定速度：**云台/操作者坐标系**（推前 = 朝云台指向方向），非车身系。
    // 底盘自己从共享 CAN2 上的 yaw DM4310 反馈算 θ，再转到车身系；cmd 不再旋转。
    float vx;
    float vy;
    // 速度前馈 (rad/s，逆时针为正)：仅 normal/hole 跟随云台时填 yaw 指令角速度，其余给 0
    float w;
    uint8_t power_boost_enable; // 1 = 在基础功率上限上加额外功率（遥控 ch8 第 1 段，由云台转发给底盘）
} gimbal2chassis_data_t;
typedef struct
{
    // 反馈速度
    float vx;
    float vy;
    float w;
} chassis2gimbal_data_t;
#pragma pack(pop)

#endif // !__APP_CMD_CHASSIS_H
