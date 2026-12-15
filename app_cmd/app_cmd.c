/**
 * @file app_cmd.c
 * @brief 指令层：把遥控器（SBUS）输入翻译成云台 / 底盘指令
 *
 * 本阶段只有 SBUS，没有视觉和 refer：
 *   - 输入：SBUS 通道 + 底盘 CAN 反馈（chassis2gimbal）；
 *   - 输出：cmd2gimbal 队列（云台 位置/速度/加速度）、底盘 CAN（gimbal2chassis）；
 *   - 视觉 comm 实例（vis_comm）只定义、未接线；refer / 发射（shoot）链路未接入。
 *
 * 每周期流程（AppCmdRun 的 3 步）：
 *   1. 收集反馈：gimbal2cmd（云台实际位置/速度）；
 *   2. 输入：选源 + 把选中源的输入统一成一组全局变量；
 *   3. 下发：全局变量 → 云台（队列）/ 底盘（CAN）。
 *
 * 输入优先级（后续接入视觉 / refer 时在此扩展）：
 *   refer > sbus；visual 只接管云台（和 shoot），且需 ch5 允许 + 视觉有目标。
 *
 * 常数：整定参数见 app_parameter.h（速度/加速度/死区/开关阈值/链路参数），
 *       机械与硬件常数见 robot_def.h（限位/零位偏置/遥控器通道标定）。
 */

// app
#include "app_cmd.h"
#include "app_cfg.h"
#include "app.h"
#include "app_cmd_chassis.h" // 底盘-云台 CAN 线协议数据结构
#include "app_cmd_gimbal.h"  // gimbal2cmd / cmd2gimbal 队列句柄与数据结构
#include "app_cmd_visual.h"  // 视觉线协议业务数据结构
#include "app_parameter.h"   // 整定参数（速度/加速度/死区/开关阈值/链路参数）
#include "app_proto_visual.h"
#include "robot_def.h" // 机械/硬件常数
// drv
#include "drv_comm.h"
#include "drv_daemon.h"
#include "drv_planner.h"
#include "drv_sbus.h"
#include "comm_media_can_idseq.h"
#include "comm_media_usb_simple.h"
#include "comm_proto_ext.h"
// bsp
#include "bsp_sys_status.h"
// lib
#include "lib_math.h"
//
#include <string.h>

/*============================================
 *              枚举 / 结构体
 *============================================*/
/* 底盘驱动档（ch8 四段开关）：只影响下发给底盘的 enabled / vx / vy / w。 */
typedef enum : uint8_t
{
    chassis_drive_boost_e = 0,   // 第 1 段：普通行驶 + 额外功率
    chassis_drive_normal_e = 1,  // 第 2 段：普通行驶（跟随云台）
    chassis_drive_free_e = 2,    // 第 3 段：自由模式（不跟随云台，w 给 0）
    chassis_drive_disable_e = 3, // 第 4 段：底盘失能（云台不受影响）
} chassis_drive_mode_e;

/*============================================
 *              实例
 *============================================*/
/* 底盘通信对话：CAN1 / IDSEQ / EXT（帧 = [0xA5][seq][汉明编码区 E][CRC8][0x5A]）。
 * CAN 差分对上的偶发位翻转先由扩展缩短汉明码（SECDED，每块纠 1 位、检 2 位）救回，
 * CRC8 再复核纠错结果（见 comm_proto_ext.h）。
 * 收发 payload 均为 13B：gimbal2chassis_data_t(13B) / chassis2gimbal_data_t(13B)：
 *   13B → 1 块 × 14B 编码区，整帧 18B（3 个 CAN 包）
 * 云台侧 tx_id = 0x100 段、rx_id = 0x110 段（底盘侧对调，见底盘 app）。
 * CAN1 是经典 CAN 总线（与电机等经典帧设备共线），故 mode 必须 CLASSIC（不可用 FD）。 */
COMM_DEF(chassis_comm, MEDIA_CAN_IDSEQ, EXT, EXT, chassis2gimbal_data_t, 13, gimbal2chassis_data_t, 13, UNPACK_IN_ISR);

/* 视觉通信对话：USB_SIMPLE / VISUAL（接收 payload 48B / 发送 payload 55B，
 * 整帧 50B / 57B ≤ 64B，单包免序号透传）。
 * 本阶段只定义实例，不登记、不配置、不收发（见 AppCmdInit 末尾的说明）。 */
COMM_DEF(vis_comm, MEDIA_USB_SIMPLE, VISUAL, VISUAL, vision_recv_t, 48, vision_send_t, 55, UNPACK_IN_ISR);

SBUS_INSTANCE_DEF(sbus_inst);         // sbus实例
static PlannerInstance pitch_planner; // pitch规划器
static PlannerInstance yaw_planner;   // yaw规划器

/*============================================
 *         大结构体变量（通信数据等）
 *============================================*/
static cmd2gimbal_data_t cmd_cmd2gimbal_data = {0};     // cmd→gimbal（队列）
static gimbal2cmd_data_t cmd_gimbal2cmd_data = {0};     // gimbal→cmd（队列）
static chassis2gimbal_data_t chassis2gimbal_data = {0}; // 底盘→云台（on_frame 同步拷贝）
static gimbal2chassis_data_t gimbal2chassis_data = {0}; // 云台→底盘（业务填写后 CommSend）

/*============================================
 *              全局变量
 *============================================*/
/* 统一后的输入：input_update 每拍写，下游（send_gimbal / send_chassis）只读这里，
 * 不再各自去读某个遥控源。 */
/* 统一状态机（ch6 三档解出）：STOP = 总开关断开/掉线，NORMAL = 跟随，
 * GYRO = 小陀螺，HOLE = 过洞。枚举值与下发给底盘的 enabled 同源。 */
static chassis_mode cmd_mode = CHASSIS_MODE_STOP;
static chassis_drive_mode_e cmd_chassis_drive = chassis_drive_normal_e; // 底盘驱动档（ch8 四段）
static uint8_t cmd_power_boost_enable = 0;                              // 额外功率（ch8 第 1 段）：随控制帧转发给底盘

// 归一化通道 (-1~1)：摇杆/开关中位 0
static float cmd_gimbal_pitch_channel = 0.0f; // 云台 pitch
static float cmd_gimbal_yaw_channel = 0.0f;   // 云台 yaw
static float cmd_chassis_vx_channel = 0.0f;   // 底盘前后
static float cmd_chassis_vy_channel = 0.0f;   // 底盘左右

/* 本拍云台 yaw 轴的指令角速度 (rad/s，世界系、逆时针为正)：取规划器输出的轨迹速度，
 * 供底盘跟随前馈使用（见 chassis_w_from_mode）。
 * 依赖 send_gimbal 先于 send_chassis 调用：两者同拍，读到的就是本拍的指令。 */
static float cmd_gimbal_yaw_rate_cmd = 0.0f;

/*============================================
 *              工具函数
 *============================================*/
// 通道死区：中位附近的抖动直接归零，避免云台/底盘缓慢漂移
static inline float channel_deadzone(float ch)
{
    return (Lib_Math_Fabs(ch) < CMD_JOYSTICK_DEADZONE) ? 0.0f : ch;
}

/* 统一状态机 → 云台目标姿态：
 *   STOP   → 云台失能
 *   HOLE   → 倒下（过洞）
 *   NORMAL / GYRO → 直立（都是"底盘跟、云台锁世界系航向"，区别只在底盘自转） */
static inline gimbal_mode gimbal_mode_from_cmd(void)
{
    switch (cmd_mode)
    {
    case CHASSIS_MODE_HOLE:
        return GIMBAL_MODE_HOLE;
    case CHASSIS_MODE_NORMAL:
    case CHASSIS_MODE_GYRO:
        return GIMBAL_MODE_STAND;
    case CHASSIS_MODE_STOP:
    default:
        return GIMBAL_MODE_STOP;
    }
}

/* 底盘自转前馈 w (rad/s)，按 app_cmd.md 的档位表（w / mode / 档位一一对应）：
 *   disable          → 0（失能，见 send_chassis）
 *   free             → 0（不跟随云台，底盘不主动转车身）
 *   gyro             → 0（小陀螺自转由**底盘按 mode 自己产生**，cmd 不再重复给 w）
 *   hole / normal    → 云台 yaw 的指令角速度（"底盘需要保证对齐"：云台转多少底盘跟多少）
 * 符号：ω_yaw 与底盘 w 都是"逆时针为正"，ff 必须为正。 */
static inline float chassis_w_from_mode(float yaw_rate_cmd)
{
    if ((chassis_drive_free_e == cmd_chassis_drive) || (CHASSIS_MODE_GYRO == cmd_mode))
        return 0.0f;

    if ((CHASSIS_MODE_NORMAL != cmd_mode) && (CHASSIS_MODE_HOLE != cmd_mode))
        return 0.0f; // stop：失能，w 给 0

    // 前馈：跟着云台的指令角速度一起转，底盘不等误差、起步即同步。
    return chassis_follow_ff * yaw_rate_cmd;
}

/*======== 回调函数 =========*/
/* 底盘接收出帧回调（UNPACK_IN_ISR：payload 指向接收缓冲，回调返回后即被覆盖，
 * 必须同步拷贝解析）。payload = 13B 帧体，memcpy 到 packed 结构体即得业务字段。 */
static void ChassisRecvOnFrame(const uint8_t *payload)
{
    memcpy(&chassis2gimbal_data, payload, sizeof(chassis2gimbal_data));
}

/*======== 反馈层：收集各模块反馈 =========*/
/* 1. 收集反馈：云台状态/位置（队列每拍取空，非阻塞；队列空时保留上一拍数据）。
 * TODO 视觉 / refer / shoot 接入后在这里补它们的反馈读取。 */
static void feedback_update(void)
{
    (void)xQueueReceive(gimbal2cmd_queue_handle, &cmd_gimbal2cmd_data, 0);
}

/*======== 输入层：各控制源 → 全局变量 =========*/
// SBUS 摇杆 → 4 通道
static void input_sbus(void)
{
    cmd_gimbal_pitch_channel = sbus_inst.sbus_data.ch[SBUS_CH_GIMBAL_PITCH];
    cmd_gimbal_yaw_channel = sbus_inst.sbus_data.ch[SBUS_CH_GIMBAL_YAW];
    cmd_chassis_vx_channel = sbus_inst.sbus_data.ch[SBUS_CH_CHASSIS_VX];
    cmd_chassis_vy_channel = sbus_inst.sbus_data.ch[SBUS_CH_CHASSIS_VY];
}

/* 安全联锁：云台/底盘的 IMU 姿态异常时强制失能，等效 SBUS CH4 关闭。
 * 云台/底盘各自在本地判断倾斜并返回状态码；这里只看两个状态码。 */
static uint8_t safety_stop_required(void)
{
    if (chassis2gimbal_data.state != CHASSIS_STATE_NORMAL)
    {
        return 1u;
    }
    if (cmd_gimbal2cmd_data.safety_state != GIMBAL_SAFETY_STATE_NORMAL)
    {
        return 1u;
    }
    return 0u;
}

/* 2. 输入：选源 + 取通道 —— 本帧谁在控，以及它的输入怎么翻译成全局变量。
 * 本阶段控制源只有 SBUS：遥控掉线或总开关断开 → 全部失能。
 * 优先级：refer > sbus；visual 只接管云台（和 shoot），需要 sbus 或 refer 开启之后接管。
 * 图传 / 键鼠 / 视觉 / refer 接入后，在这里追加各自的在线判断、优先级与输入函数。 */
static void input_update(void)
{
    // 默认：无控制源 → 失能停车，4 通道回中位
    cmd_mode = CHASSIS_MODE_STOP;
    cmd_chassis_drive = chassis_drive_normal_e;
    cmd_power_boost_enable = 0;
    cmd_gimbal_pitch_channel = 0.0f;
    cmd_gimbal_yaw_channel = 0.0f;
    cmd_chassis_vx_channel = 0.0f;
    cmd_chassis_vy_channel = 0.0f;

    if (safety_stop_required())
        return; // 云台或底盘 IMU 大角度异常 → 全程失能（等效 CH4 关闭）
    if (DaemonIsOnline(sbus_inst.daemon) != 1)
        return; // 遥控掉线 → 失能
    if (sbus_inst.sbus_data.ch[SBUS_CH_ENABLE] <= CMD_SWITCH_HALF)
        return; // 总开关断开 → 失能停车

    /* 状态机（ch6，三档）：从上到下 -1 = 过洞（上档）、0 = 跟随（中档）、
     * +1 = 小陀螺（下档）。若实车拨杆方向相反，交换首尾两个判断即可。 */
    const float sw = sbus_inst.sbus_data.ch[SBUS_CH_MODE];
    if (sw < -CMD_SWITCH_HALF)
        cmd_mode = CHASSIS_MODE_HOLE; // 上档
    else if (sw > CMD_SWITCH_HALF)
        cmd_mode = CHASSIS_MODE_GYRO; // 下档
    else
        cmd_mode = CHASSIS_MODE_NORMAL; // 中档

    /* 底盘驱动档（ch8，四段）：-1 端 → +1 端依次为
     *   普通+额外功率 / 普通 / 自由模式 / 底盘失能。
     * 额外功率只是第 1 段的附加属性，转发给底盘。 */
    const float cd = sbus_inst.sbus_data.ch[SBUS_CH_CHASSIS_DRIVE];
    if (cd < CMD_CHASSIS_DRIVE_SEG_1)
        cmd_chassis_drive = chassis_drive_boost_e;
    else if (cd < CMD_CHASSIS_DRIVE_SEG_2)
        cmd_chassis_drive = chassis_drive_normal_e;
    else if (cd < CMD_CHASSIS_DRIVE_SEG_3)
        cmd_chassis_drive = chassis_drive_free_e;
    else
        cmd_chassis_drive = chassis_drive_disable_e;
    cmd_power_boost_enable = (chassis_drive_boost_e == cmd_chassis_drive) ? 1u : 0u;

    // 取 4 通道：本阶段只有 SBUS 一路
    input_sbus();
}

/* yaw 过洞（非直立状态）指令限幅：只用 gimbal 反馈的两路量
 *   yaw_position        IMU 世界系 yaw
 *   yaw_motor_position  yaw 电机单圈编码器（raw）
 * 算 θ = wrap(raw - chassis_gimbal_offset)，底盘朝向估计 = wrap(IMU yaw - θ)，
 * 再把 cmd 的 yaw 指令相对该朝向的关节角夹到 [YAW_HOLE_LIMIT_MIN, YAW_HOLE_LIMIT_MAX]。
 * 这是“直接对角度限幅”：不读底盘速度，也不做低力矩门控/底盘朝向滤波。
 * 仅在云台反馈状态为 RISING/FALLING/LYING 时生效；直立态不限幅。
 * GYRO→HOLE 等待 yaw 对正时 gimbal 保持 STAND（等 fall_permitted），因此这里不会
 * 提前夹指令，底盘的 HOLE 跟随可以先把车身转到对正位置。
 * 与 pitch 的位置限幅对齐：本拍被夹时把 yaw 规划器累加器拉回限位值，避免摇杆
 * 持续打满时积分饱和（反方向输入仍立即恢复）。
 * 注意：限位后的目标位置在窗口边沿，边沿本身随底盘/柔性转动（C_est_dot =
 * IMU yaw rate − 编码器角速度）。本拍被夹时必须把速度前馈设成这个边沿速度，
 * 不能清 0，也不能继续用规划器速度：清 0/恢复会在边沿上高频切换（实测 ~54 Hz），
 * 速度环来回打力矩，就是持续旋转时的震动声。限幅/未限幅的速度前馈统一做一阶
 * 低通，既压住同步带 ~54 Hz 的边沿速度分量，也把切换时的速度阶梯磨平。 */
static void yaw_cmd_limit_in_hole(PlannerOutput_s *out, float dt)
{
    /* 窗口边沿速度前馈滤波器（仅非直立状态有效；离开状态时重新初始化）。 */
    static float yaw_edge_rate_lpf = 0.0f;
    static uint8_t yaw_edge_rate_valid = 0;

    const gimbal_state_e state = cmd_gimbal2cmd_data.state;
    const uint8_t in_hole = ((GIMBAL_STATE_RISING_e == state) || (GIMBAL_STATE_FALLING_e == state) || (GIMBAL_STATE_LYING_e == state)) ? 1u : 0u;
    if (!in_hole)
    {
        yaw_edge_rate_valid = 0;
        return;
    }

    /* 窗口边沿 = 底盘朝向估计 C_est = IMU yaw − θ；它的导数就是两路反馈速度之差。 */
    const float edge_rate = cmd_gimbal2cmd_data.yaw_vel - cmd_gimbal2cmd_data.yaw_motor_vel;

    const float yaw_joint = Lib_Math_WrapAngleNegPIToPI(cmd_gimbal2cmd_data.yaw_motor_position - chassis_gimbal_offset);
    const float chassis_heading = Lib_Math_WrapAngleNegPIToPI(cmd_gimbal2cmd_data.yaw_position - yaw_joint);
    const float yaw_err = Lib_Math_WrapAngleNegPIToPI(out->position - chassis_heading);
    const float yaw_err_limited = Lib_Math_Clamp(yaw_err, YAW_HOLE_LIMIT_MIN, YAW_HOLE_LIMIT_MAX);

    /* 限幅时目标位置在窗口边沿，速度前馈应为边沿导数；未限幅时仍是规划器速度。
     * 两种状态都过同一个一阶低通：既压住同步带 ~54Hz 的边沿速度分量，也把
     * 限幅/未限幅来回切换时的速度前馈阶梯磨平（原来 0/规划器速度切换会震）。 */
    float target_speed = out->speed;
    if (yaw_err_limited != yaw_err)
    {
        const float yaw_cmd = chassis_heading + yaw_err_limited;
        out->position = Lib_Math_WrapAngleNegPIToPI(yaw_cmd);
        yaw_planner.ref_position = out->position;
        target_speed = edge_rate;
    }

    const float old_lpf = yaw_edge_rate_lpf;
    const uint8_t lpf_was_valid = yaw_edge_rate_valid;
    if (!yaw_edge_rate_valid)
    {
        yaw_edge_rate_lpf = target_speed;
        yaw_edge_rate_valid = 1;
    }
    else if (dt > 0.0f)
    {
        const float alpha = dt / (YAW_HOLE_SPEED_LPF_TAU_S + dt);
        yaw_edge_rate_lpf += alpha * (target_speed - yaw_edge_rate_lpf);
    }
    out->speed = yaw_edge_rate_lpf;
    /* 加速度前馈同步用低通后速度的差分，避免在限幅/未限幅之间跟着规划器加速度
     * (±max_acc) 来回跳，给速度环再叠一层 54Hz 的惯量前馈扰动。首次进洞/滤波
     * 刚初始化时直接给 0，避免用旧滤波器状态算出一次假的大加速度尖峰。 */
    out->acceleration = (lpf_was_valid && (dt > 0.0f)) ? ((yaw_edge_rate_lpf - old_lpf) / dt) : 0.0f;
}

/*======== 发送层：全局变量 → 各执行器 =========*/
// 给云台（队列）：全局输入 → 位置/速度/加速度
static void send_gimbal(float dt)
{
    // 默认：失能（mode 由状态机给，stop 时 motor 侧不动作）+ 设定值清零
    cmd_cmd2gimbal_data.mode = gimbal_mode_from_cmd();
    cmd_cmd2gimbal_data.pitch_x = 0.0f;
    cmd_cmd2gimbal_data.pitch_v = 0.0f;
    cmd_cmd2gimbal_data.pitch_a = 0.0f;
    cmd_cmd2gimbal_data.yaw_x = 0.0f;
    cmd_cmd2gimbal_data.yaw_v = 0.0f;
    cmd_cmd2gimbal_data.yaw_a = 0.0f;

    /* 规划器位置累加器为开环累加（不读反馈）。以下情况把 **pitch** 累加器播种到 0
     * （0 = 上 pitch 水平，即"站立"基准）：
     *   ① 失能：使能首拍目标就是 0，不沿用失能前的旧目标；
     *   ② 过洞：洞态/倒下过程中上 pitch 由 gimbal 自己按位姿斜坡驱动，cmd 不跟摇杆，
     *      目标归零 —— 这样"过洞 → 重新站立"时炮管目标自然回到 0。
     * yaw 仍按失能播种（环绕轴，用实测世界系航向锚定）。
     * TODO 过洞档的摩擦轮降速放行（gimbal_mode_effective）等 shoot 链路接入后补。 */
    const uint8_t seed_position = (CHASSIS_MODE_STOP == cmd_mode) ? 1u : 0u;
    const uint8_t pitch_seed_zero = (CHASSIS_MODE_STOP == cmd_mode) || (CHASSIS_MODE_HOLE == cmd_mode);

    PlannerInput_s in = {0}; // 值初始化，避免漏赋值字段（尤其 seed）
    PlannerOutput_s out;

    /* pitch：摇杆 -1~1 → 目标速度 → 规划器，输出 pitch_x（rad，正 = 抬升，0 = 上 pitch 水平）。
     * 摇杆向上推 = pitch_x 增加（实测：原来的取反是反的，已去掉）。
     * 机械限位见 AppCmdInit 的规划器配置：pos_limit = [PITCH_POS_LIMIT_MIN, PITCH_POS_LIMIT_MAX]
     * （上 pitch 相对水平可动范围，来自 robot_def.h）。 */
    in.seed = pitch_seed_zero;
    in.current_position = 0.0f; // 播种基准：0 = 上 pitch 水平
    in.current_speed = cmd_gimbal2cmd_data.pitch_vel;
    in.current_acceleration = 0.0f; // 电机无加速度反馈
    in.target_cmd = pitch_seed_zero ? 0.0f : channel_deadzone(cmd_gimbal_pitch_channel);
    PlannerCalculate(&pitch_planner, &in, &out);
    cmd_cmd2gimbal_data.pitch_x = out.position;
    cmd_cmd2gimbal_data.pitch_v = out.speed;
    cmd_cmd2gimbal_data.pitch_a = out.acceleration;

    // yaw：环绕模式（无限旋转）。累加器以 IMU 世界系航向为锚点（播种拍），开环累加
    // 天然就是"锁世界系航向"：底盘被推动/自转不会改变目标，云台反向补偿。
    in.seed = seed_position;
    in.current_position = cmd_gimbal2cmd_data.yaw_position;
    in.current_speed = cmd_gimbal2cmd_data.yaw_vel;
    in.current_acceleration = 0.0f;
    // 取反：yaw 已约定逆时针为正（gimbal 端电机方向镜像），此处补偿以保持摇杆物理转向不变
    in.target_cmd = channel_deadzone(-cmd_gimbal_yaw_channel);
    PlannerCalculate(&yaw_planner, &in, &out);
    const float yaw_rate_cmd_raw = out.speed;
    /* 过洞限位：用 gimbal 反馈的 IMU yaw + yaw 编码器直接算关节角，夹 cmd 指令。
     * 位移/速度被夹时 yaw_cmd_limit_in_hole 会回写规划器累加器，避免继续积分。 */
    yaw_cmd_limit_in_hole(&out, dt);
    cmd_cmd2gimbal_data.yaw_x = out.position;
    cmd_cmd2gimbal_data.yaw_v = out.speed;
    cmd_cmd2gimbal_data.yaw_a = out.acceleration;
    // 底盘跟随前馈：用**限幅前**的规划器速度。云台指令到窗口边沿时，云台自己的
    // 速度前馈会被清零，但底盘仍要按操作者要求的角速度转，才能把相对角带回窗口内；
    // 若这里用限幅后的 out.speed，底盘 w 会被清零，整车就转不动。
    cmd_gimbal_yaw_rate_cmd = (CHASSIS_MODE_STOP == cmd_mode) ? 0.0f : yaw_rate_cmd_raw;

    xQueueOverwrite(cmd2gimbal_queue_handle, &cmd_cmd2gimbal_data);
}

/* 给底盘（CAN，每周期一帧；接收已由 CAN 中断写入 chassis2gimbal_data）
 *
 * 全舵底盘的接口约定（见 app/all_rudder_chassis/ob_chassis/1/interface.md）：
 *   - cmd 只给 vx / vy / w，**不给角度**；
 *   - 底盘自己读云台 yaw 电机反馈（yaw DM4310 现在和 comm 同一条 CAN2，
 *     0x011 回帧底盘能直接收到），扣 chassis_gimbal_offset 得到 θ，
 *     自己把云台/操作者系的 (vx, vy) 旋转到车身系。
 * 所以这里 **不能再做 θ 旋转**：旧半舵是云台转、底盘只执行车身系速度；
 * 新全舵底盘自己转，云台再转一次会变成双重旋转。vx/vy 保持操作者坐标系：
 * 推前 = 朝云台指向的方向平移，与车身当前朝向无关。
 *
 * 帧内各量的来源（档位表见 app_cmd.md）：
 *   enabled     : 统一状态机（ch6）+ 驱动档（ch8）；自由档单独报 CHASSIS_MODE_FREE
 *   vx / vy     : 云台/操作者坐标系平动速度（**不旋转**，底盘自己转车身系）
 *   w           : 只有 hole / normal 给 yaw 前馈，free / gyro / disable 给 0
 *   power_boost : ch8 第 1 段
 * 帧里**不带目标角**：跟转与自转都是底盘自己的事（底盘自己转），cmd 只给模式与速度。 */
static void send_chassis(void)
{
    // 满舵平动速度：本车没有速度旋钮，固定取 robot_def.h 的上限
    const float vx_stick = channel_deadzone(cmd_chassis_vx_channel) * chassis_translate_speed;
    const float vy_stick = channel_deadzone(cmd_chassis_vy_channel) * chassis_translate_speed;

    if ((CHASSIS_MODE_STOP == cmd_mode) || (chassis_drive_disable_e == cmd_chassis_drive))
    {
        /* 总开关断开/掉线 / ch8 第 4 段：底盘失能（只影响底盘，云台照常工作），指令全给 0 */
        gimbal2chassis_data.mode_boost = CHASSIS_COMM_PACK_MODE_BOOST(CHASSIS_MODE_STOP, cmd_power_boost_enable);
        gimbal2chassis_data.vx = 0.0f;
        gimbal2chassis_data.vy = 0.0f;
        gimbal2chassis_data.w = 0.0f;
        CommSend(&chassis_comm, (uint8_t *)&gimbal2chassis_data);
        return;
    }

    // 自由档：照常给速度，但不报状态机（底盘侧据此关闭角度跟随）；其余档位原样报 mode
    chassis_mode mode_out = (chassis_drive_free_e == cmd_chassis_drive) ? CHASSIS_MODE_FREE : cmd_mode;
    /* HOLE→GYRO：云台还在起立/未直立时，底盘先不要进小陀螺（否则底盘先转，
     * yaw 因过洞限位跟着底盘转到直立）。等云台反馈 state=STAND 后再把 GYRO 发给底盘。 */
    if ((CHASSIS_MODE_GYRO == mode_out) && (GIMBAL_STATE_STAND_e != cmd_gimbal2cmd_data.state))
    {
        mode_out = CHASSIS_MODE_NORMAL;
    }
    gimbal2chassis_data.mode_boost = CHASSIS_COMM_PACK_MODE_BOOST(mode_out, cmd_power_boost_enable);
    // 操作者坐标系，底盘侧用共享 CAN2 上的 yaw 反馈自己转车身系
    gimbal2chassis_data.vx = vx_stick;
    gimbal2chassis_data.vy = -vy_stick; // 取反
    gimbal2chassis_data.w = chassis_w_from_mode(cmd_gimbal_yaw_rate_cmd);

    CommSend(&chassis_comm, (uint8_t *)&gimbal2chassis_data);
}

/* 3. 把统一的全局变量发送给其他模块（shoot，gimbal，chassis，visual） */
static void send_all(float dt)
{
    // TODO 视觉 / shoot 链路接入后在这里补 send_vision() / send_shoot()
    send_gimbal(dt); // 给云台（队列）
    send_chassis();  // 给底盘（CAN）
}

/*============================================
 *              函数
 *============================================*/
void AppCmdInit(void)
{
    // 注册 SBUS（仅硬件绑定）
    BSP_ASSERT_APP_CALL(SBUSRegister(&sbus_inst));

    // 配置 SBUS（硬件映射 + 运行参数）
    SBUS_Config_s sbus_cfg = {
        .uart_e = UART_SBUS,
        .daemon_reload = SBUS_DAEMON_RELOAD_MS,
        .daemon_fault = DAEMON_FAULT_NONE,
        .lost_timeout_ms = SBUS_LOST_TIMEOUT_MS,
        // 通道原始值范围（SBUS 协议标准值，换遥控器/重新校准时改这里）
        .ch_range =
            {
                .ch_min = FS_SBUS_CH_MIN,
                .ch_max = FS_SBUS_CH_MAX,
                .ch_center = FS_SBUS_CH_CENTER,
            },
    };
    BSP_ASSERT_APP_CALL(SBUSConfig(&sbus_inst, &sbus_cfg));

    /* 初始化规划器（位置模式/位置范围/最大速度/最大加速度）。
     * pitch：限幅模式，范围取 robot_def.h 的上 pitch 相对水平机械限位：
     *   pitch_x 正 = 抬升、0 = 上 pitch 水平，故 pos_limit = [PITCH_POS_LIMIT_MIN, PITCH_POS_LIMIT_MAX]
     *   （PITCH_POS_LIMIT_MIN 是负的最大俯角、MAX 是正的最大仰角）。
     *   下 pitch 姿态变化带来的可达范围收窄由 gimbal 侧按位姿再限一次。 */
    Planner_Init_Config_s pitch_cfg = {
        .position_mode = PLANNER_POS_LIMITED,
        .pos_limit_min = PITCH_POS_LIMIT_MIN,
        .pos_limit_max = PITCH_POS_LIMIT_MAX,
        .max_speed = pitch_speed,
        .max_acc = pitch_acceleration,
    };
    BSP_ASSERT_APP_CALL(PlannerInit(&pitch_planner, &pitch_cfg));

    // yaw：无限旋转 → 环绕模式（±π 归一化）
    Planner_Init_Config_s yaw_cfg = {
        .position_mode = PLANNER_POS_WRAP,
        .pos_limit_min = -M_PI,
        .pos_limit_max = M_PI,
        .max_speed = yaw_speed,
        .max_acc = yaw_acceleration,
    };
    BSP_ASSERT_APP_CALL(PlannerInit(&yaw_planner, &yaw_cfg));

    // 底盘通信（CAN1 / IDSEQ / EXT）：登记 + 配置介质（ID 段/帧格式）+ 链路看门狗。
    // 一个实例双向：云台在 tx_id 段发、rx_id 段收（idseq 后端已支持收发异段）。
    CommMediaCanIdseqConfig_s chassis_comm_media_cfg = {
        .can_e = CHASSIS_COMM_CAN,
        .tx_id = CHASSIS_COMM_TX_ID, /* 云台→底盘 ID 段基址 */
        .rx_id = CHASSIS_COMM_RX_ID, /* 底盘→云台 ID 段基址 */
        .frame_type = CAN_STANDARD_DATA_FRAME,
        .mode = CAN_FRAME_FORMAT_CLASSIC, /* 与经典 CAN 设备共线，不可用 FD */
        .timeout_ms = CHASSIS_COMM_CAN_TIMEOUT_MS,
    };
    CommConfig_s chassis_comm_cfg = {
        .media_cfg = &chassis_comm_media_cfg, /* CAN 后端必须有介质配置（ID 段在此写入） */
        .on_frame = ChassisRecvOnFrame,
        .daemon_fault = DAEMON_FAULT_NONE,
        .daemon_reload = CHASSIS_COMM_DAEMON_RELOAD_MS,
    };
    BSP_ASSERT_APP_CALL(CommRegister(&chassis_comm));
    BSP_ASSERT_APP_CALL(CommConfig(&chassis_comm, &chassis_comm_cfg));

    /* 视觉通信（inst = vis_comm）：本阶段**不接线** —— 不登记协议后端、不 CommRegister /
     * CommConfig、不收发。实例保留在这里，接入视觉时按下面的顺序补齐即可：
     *   CommProtoRegisterBackend(&g_visual_backend);  // 须在 CommRegister 之前
     *   CommConfig_s vis_cfg = { .media_cfg = &(USB_Config_s){0}, .on_frame = ..., .daemon_reload = 10 };
     *   CommRegister(&vis_comm); CommConfig(&vis_comm, &vis_cfg);
     * 并在 input_update 里加视觉接管、在发送层补 send_vision。 */
}

void AppCmdRun(float dt, uint64_t time_stamp)
{
    (void)time_stamp;
    // 1. 收集反馈
    feedback_update();

    // 2. 输入：选源 + 把选中源的输入翻译成统一 4 通道
    input_update();

    // 3. 统一上下文 → 各执行器设定值并发送
    send_all(dt);
}
