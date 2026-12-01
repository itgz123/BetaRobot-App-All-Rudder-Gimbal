/**
 * @file app_gimbal.c
 * @brief 云台控制：三轴电机 + IMU 姿态 + 状态机 + cmd 指令
 *
 * 当前阶段：**先调下 pitch（pitchdown）**
 *   - 三轴轴控都还是 AXIS_LITE_STAGE_FIXED_TORQUE；
 *   - 下 pitch 放开力矩：重力前馈 + 老代码的 app 层速度环 / 直立偏置（参数见 app_parameter.h）；
 *   - pitchup / yaw 力矩上限仍为 0（零力矩），暂不参与；
 *   - 数据链完整运行：cmd 接收 → 反馈后处理 → IMU 融合 → 状态机 → 三轴给定
 *     → gimbal2cmd 回传，可用 Live Watch / VOFA 观察。
 *
 * 控制律结构参考 half_rudder_gimbal/app_gimbal（同一套状态机与三轴解算）。
 * TODO 下 pitch 调好后：pitchup / yaw 轴 stage 改 AXIS_LITE_STAGE_NORMAL，
 *      重力/惯量/PID 按实车整定；底盘加速度门控（需要 cmd2gimbal 帧带 chassis_vx/vy）后续补。
 */

// app
#include "app_gimbal.h"
#include "app_cfg.h"
#include "app.h"
#include "app_cmd_gimbal.h" // gimbal2cmd / cmd2gimbal 队列句柄与数据结构
#include "app_parameter.h"  // 整定参数（电机 CAN/ID、三轴控制核/轴控、姿态过渡）
#include "robot_def.h"      // 机械常数（限位/零位/减速比/IMU 安装偏置）
// drv / drvlib
#include "drv_bmi088.h"
#include "drv_dmmotor.h"
#include "drv_vofa.h" // VOFA+ JustFloat 遥测（IMU 安装标定）
#include "drvlib_bmi088_kalman.h"
#include "lib_axis_pid_lite.h"
#include "lib_fsm_table.h"     // 表驱动状态机（云台状态机）
#include "lib_imu_transform.h" // IMU 系 → 基座系（陀螺/加速度 + 杆臂补偿）
#include "lib_motor.h"
// lib
#include "lib_math.h"
// bsp
#include "bsp_sys_status.h"
// std
#include <stdbool.h>

/*============================================
 *              实例（9 电机 + 1 IMU）
 *============================================*/
/* 每轴 3 个实例，从上到下：协议驱动 → 反馈后处理 → 轴控（算力矩）。 */
DRV_DMMOTOR_INSTANCE_DEF(pitchdown_motor); // 下 pitch：DM 电机驱动
LIB_MOTOR_INSTANCE_DEF(pitchdown_ctrl);    // 下 pitch：反馈后处理（多圈/方向/低通）
static AxisPidLiteInstance pitchdown_axis; // 下 pitch：轴控

DRV_DMMOTOR_INSTANCE_DEF(pitchup_motor); // 上 pitch：DM 电机驱动
LIB_MOTOR_INSTANCE_DEF(pitchup_ctrl);    // 上 pitch：反馈后处理
static AxisPidLiteInstance pitchup_axis; // 上 pitch：轴控

DRV_DMMOTOR_INSTANCE_DEF(yaw_motor); // yaw：DM 电机驱动
LIB_MOTOR_INSTANCE_DEF(yaw_ctrl);    // yaw：反馈后处理
static AxisPidLiteInstance yaw_axis; // yaw：轴控

/* IMU：drvlib_bmi088_kalman（内含 BMI088 通信 + 线性卡尔曼姿态融合） */
BMI088_KALMAN_INSTANCE_DEF(bmi088);

/*============================================
 *              变量
 *============================================*/
/* PC 端标定结果（写死进固件；换 IMU / 拆装 / 改安装后必须重新标定并重烧）。
 * TODO 全舵云台 IMU 标定后填：未标定 = 全 0 = 不修正。 */
static const BMI088_Calib_s s_bmi088_calib = {
    .gyro = {.bias = {0.0f, 0.0f, 0.0f}},
};

/* cmd→gimbal：每拍取空（非阻塞），队列空时保留上一拍数据；gimbal→cmd 每拍回传 */
static cmd2gimbal_data_t gimbal_cmd2gimbal_data = {0};
static gimbal2cmd_data_t gimbal_app2cmd_data = {0};

/* IMU 系 → 基座系变换（安装矩阵来自 robot_def.h，杆臂 pos = 0） */
static LibImuTransform_Instance_s s_imu_itf;

/* ================= 重要中间量（每拍在 AppGimbalRun 更新，Live Watch 观察用）================= */
/* ---- 基座 3 轴姿态（IMU 经安装矩阵换算到基座系后的 ZYX 欧拉角）----
 *   gimbal_base_roll  ：横滚 (rad)
 *   gimbal_base_pitch ：俯仰 (rad)，**正 = 低头**
 *   gimbal_base_yaw   ：航向 (rad)，逆时针为正 */
static float gimbal_base_roll = 0.0f;
static float gimbal_base_pitch = 0.0f;
static float gimbal_base_yaw = 0.0f;
static float gimbal_base_pitch_rate = 0.0f; // 基座 pitch 角速度 (rad/s)
static float gimbal_base_yaw_rate = 0.0f;   // 基座 yaw 角速度 (rad/s)

/* ---- IMU 原始姿态（KF 的 IMU 机体系 ZYX 角，含安装倾角；用于和基座姿态对照）---- */
static float gimbal_imu_roll = 0.0f;
static float gimbal_imu_pitch = 0.0f;
static float gimbal_imu_yaw = 0.0f;

/* ---- 关节量 ---- */
static float gimbal_pitchdown_pos = 0.0f;    // 下 pitch 关节位置（编码器处理后，rad）
static float gimbal_pitchup_pos = 0.0f;      // 上 pitch 内部关节坐标 x（rad）
static float gimbal_yaw_rel = 0.0f;          // 云台相对底盘的 yaw 夹角（编码器，rad）
static float gimbal_yaw_limit_active = 0.0f; // yaw 限幅是否生效（1 = 过洞/立起中）
static float gimbal_yaw_limit_min = 0.0f;    // yaw 允许窗口下界（世界系，rad）
static float gimbal_yaw_limit_max = 0.0f;    // yaw 允许窗口上界（世界系，rad）
static float gimbal_yaw_chassis_est = 0.0f;  // 底盘世界系朝向估计（用于过洞 yaw 窗口）
static uint8_t gimbal_yaw_chassis_valid = 0; // 底盘朝向估计有效（进入过洞状态后锁存/更新）

/* ---- 末端连杆（炮管）世界系 pitch 与角速度 ----
 * 与 gimbal_base_pitch 同一约定：**正 = 低头**（绕基座 y 轴逆时针为正），0 = 世界水平 */
static float gimbal_pitchup_world_pitch = 0.0f;
static float gimbal_pitchup_world_pitch_vel = 0.0f;

/* ---- 状态机 / 三轴给定 ---- */
static gimbal_state_e gimbal_state = GIMBAL_STATE_DISABLE_e;
static AxisLiteRef_s gimbal_pitchdown_ref;
static AxisLiteRef_s gimbal_pitchup_ref;
static AxisLiteRef_s gimbal_yaw_ref;

/* 上次周期重发使能的时刻 (ms) */
static uint64_t gimbal_enable_last_ms = 0;

/* 三轴力矩设定值 (Nm)：轴控输出 + app 层附加项（控制坐标系：下 pitch 以"位置增大"为正）。 */
static float pitchdown_motor_setref = 0.0f;
static float pitchup_motor_setref = 0.0f;
static float yaw_motor_setref = 0.0f;

/* 下 pitch 力矩分项（控制系：位置增大=抬头为正），调参看这几项 */
static float gimbal_pitchdown_ff = 0.0f;              // 重力前馈（app 层：幅值·cos(连杆世界系角)）
static float gimbal_pitchdown_link_angle = 0.0f;      // 下 pitch 连杆的世界系角 (rad，含基座 pitch)
static float gimbal_pitchdown_link_angle_rate = 0.0f; // 下 pitch 连杆的世界系角速度 (rad/s)
static float gimbal_pitchdown_link_scale = 1.0f;      // 关节角 → 连杆世界角的斜率 (rad/rad)
static float gimbal_pitchup_ff = 0.0f;                // 上 pitch 重力前馈 = 幅值·cos(末端连杆世界系 pitch)
static float gimbal_pitchdown_v_ref = 0.0f;           // 速度环给定 (rad/s)
static float gimbal_pitchdown_vel_term = 0.0f;        // 速度环输出 = KV·(v_ref − speed)
static float gimbal_pitchdown_bias_term = 0.0f;       // 直立偏置 + 上→下耦合

/* 实际下发到 DM 的三轴力矩 (Nm；下 pitch 与 setref 相同，输出方向 NORMAL) */
static float gimbal_pitchdown_out = 0.0f;
static float gimbal_pitchup_out = 0.0f;
static float gimbal_yaw_out = 0.0f;

/* 姿态过渡用位置设定值（内部关节坐标，rad）与状态边沿检测 */
static float pitchdown_posture_ref = 0.0f;
static float pitchup_posture_ref = 0.0f;
static gimbal_state_e gimbal_state_last = GIMBAL_STATE_DISABLE_e;

/* yaw 对正后锁存：一旦开始倒下就允许走完，不因中途 θ 抖动又停在半路 */
static uint8_t gimbal_fall_permitted = 0;

/*============================================
 *              工具函数
 *============================================*/
/* 把 *cur 每拍朝 target 最多挪 max_delta，返回实际步长（再除 dt 作为速度前馈） */
static inline float GimbalSlewStep(float *cur, float target, float max_delta)
{
    const float step = Lib_Math_Clamp(target - *cur, -max_delta, max_delta);
    *cur += step;
    return step;
}

/* DM 掉线恢复：通信丢失后电机会自行退出 MIT 模式；drv 层不持有使能状态
 * （不知道该不该重发），由 app 在 daemon 离线回调里重发使能。 */
static void GimbalDMMotorReenable(void *owner)
{
    DrvDMMotorSendCmd((DrvDMMotor_s *)owner, DRV_DM_CMD_MOTOR_MODE);
}

/*============================================
 *              云台状态机（lib_fsm_table）
 *   状态 = 机构实际姿态，不是 cmd 下发的档位：
 *     失能 ←→ { 立起中 → 直立 } / { 倒下中 → 倒下 }
 *   驱动量有两个：
 *     ① cmd 下发的 gimbal_mode → 目标姿态：STOP = 失能、STAND = 直立、HOLE = 倒下
 *       （小陀螺在云台侧与普通同姿态：差异是底盘 w，由 cmd 算，云台不参与）
 *     ② 下 pitch 位置 → 实际姿态：拿 pitchdown_position_max / min 两端点判"到位"
 *   产出：本状态下哪几轴由 cmd / 姿态目标驱动 ——
 *     失能  ：三轴输出 0（电机保持使能，仍发零力矩帧）
 *     立起中：下 pitch 朝 max（app 层速度环），上 pitch 跟随 cmd 设定值
 *     直立  ：下 pitch 保持 max（重力前馈 + 偏置 + 上 pitch 单向耦合），上 pitch 跟随 cmd
 *     倒下中：down 朝 min、上 pitch 相对角回 0；但**要先等 yaw 与底盘对正**
 *     倒下  ：下 pitch 输出 0（靠自重/限位停住），上 pitch 保持在 0
 *   yaw 在除失能外的所有状态继续控世界系航向。
 *============================================*/
typedef enum : uint8_t
{
    gimbal_ev_update_e = 0, // cmd 下发模式 或 机构实际姿态 变了
} gimbal_event_e;

/* 由下 pitch 位置解出的实际姿态：机构行程的两端 + 中间 */
typedef enum : uint8_t
{
    gimbal_posture_unknown_e = 0, // 在两端之间（运动中）
    gimbal_posture_stand_e = 1,   // 已抬到直立端
    gimbal_posture_lye_e = 2,     // 已落到倒下端
} gimbal_posture_e;

typedef struct
{
    gimbal_mode mode;              // 本拍 cmd 下发的模式（目标姿态来源）
    gimbal_mode mode_last;         // 上一拍模式（边沿检测）
    gimbal_posture_e posture;      // 本拍由位置解出的实际姿态（守卫读它）
    gimbal_posture_e posture_last; // 上一拍姿态（边沿检测）
} GimbalFsmCtx_s;

static GimbalFsmCtx_s gimbal_fsm_ctx;
static LibFsmTableInstance_s gimbal_fsm;

/*---------------- 守卫 ----------------*/
/* 守卫必须无副作用且幂等（同一 from/event 的多条规则会依次求值）。
 * 下面五个条件互斥，故表内先后只决定"失能优先"这一条语义。 */
static bool GimbalFsmGuardDisable(void *ctx, const void *event_data)
{
    (void)event_data;
    return (GIMBAL_MODE_STOP == ((GimbalFsmCtx_s *)ctx)->mode);
}
static bool GimbalFsmGuardNeedRise(void *ctx, const void *event_data)
{
    (void)event_data;
    const GimbalFsmCtx_s *c = (const GimbalFsmCtx_s *)ctx;
    return (GIMBAL_MODE_STAND == c->mode) && (gimbal_posture_stand_e != c->posture);
}
static bool GimbalFsmGuardStandReached(void *ctx, const void *event_data)
{
    (void)event_data;
    const GimbalFsmCtx_s *c = (const GimbalFsmCtx_s *)ctx;
    return (GIMBAL_MODE_STAND == c->mode) && (gimbal_posture_stand_e == c->posture);
}
static bool GimbalFsmGuardNeedFall(void *ctx, const void *event_data)
{
    (void)event_data;
    const GimbalFsmCtx_s *c = (const GimbalFsmCtx_s *)ctx;
    return (GIMBAL_MODE_HOLE == c->mode) && (gimbal_posture_lye_e != c->posture);
}
static bool GimbalFsmGuardLyeReached(void *ctx, const void *event_data)
{
    (void)event_data;
    const GimbalFsmCtx_s *c = (const GimbalFsmCtx_s *)ctx;
    return (GIMBAL_MODE_HOLE == c->mode) && (gimbal_posture_lye_e == c->posture);
}

/*---------------- 转移表 ----------------*/
/* 源状态一律通配：五条守卫已把 (目标姿态 × 实际姿态) 完全划分，落点唯一；
 * 表顺序 = 优先级，失能排最前（cmd 说 stop 时无论机构在哪都直接进失能）。 */
static const LibFsmTableTransition_s gimbal_fsm_table[] = {
    {LIB_FSM_TABLE_ANY_STATE, gimbal_ev_update_e, GIMBAL_STATE_DISABLE_e, GimbalFsmGuardDisable, NULL, LIB_FSM_TABLE_TRANS_EXTERNAL},
    {LIB_FSM_TABLE_ANY_STATE, gimbal_ev_update_e, GIMBAL_STATE_RISING_e, GimbalFsmGuardNeedRise, NULL, LIB_FSM_TABLE_TRANS_EXTERNAL},
    {LIB_FSM_TABLE_ANY_STATE, gimbal_ev_update_e, GIMBAL_STATE_STAND_e, GimbalFsmGuardStandReached, NULL, LIB_FSM_TABLE_TRANS_EXTERNAL},
    {LIB_FSM_TABLE_ANY_STATE, gimbal_ev_update_e, GIMBAL_STATE_FALLING_e, GimbalFsmGuardNeedFall, NULL, LIB_FSM_TABLE_TRANS_EXTERNAL},
    {LIB_FSM_TABLE_ANY_STATE, gimbal_ev_update_e, GIMBAL_STATE_LYING_e, GimbalFsmGuardLyeReached, NULL, LIB_FSM_TABLE_TRANS_EXTERNAL},
};
LIB_FSM_TABLE_CHECK_TABLE(gimbal_fsm_table);

/*---------------- 每拍推进 ----------------*/
/* 姿态是 (模式, 位置) 的函数，但换状态的两条边（cmd 换档、机构到位）各自只在**变化**时
 * 派发：否则同值也走一次外部转移（退出+进入各跑一遍）。 */
static void GimbalFsmUpdate(gimbal_mode mode, float pitchdown_pos)
{
    gimbal_fsm_ctx.mode = mode;
    gimbal_fsm_ctx.posture = gimbal_posture_unknown_e;
    if (pitchdown_pos >= pitchdown_position_max - GIMBAL_POSTURE_STAND_EPS)
    {
        gimbal_fsm_ctx.posture = gimbal_posture_stand_e;
    }
    else if (pitchdown_pos <= pitchdown_position_min + GIMBAL_POSTURE_LYE_EPS)
    {
        gimbal_fsm_ctx.posture = gimbal_posture_lye_e;
    }
    if ((mode != gimbal_fsm_ctx.mode_last) || (gimbal_fsm_ctx.posture != gimbal_fsm_ctx.posture_last))
    {
        LibFsmTableDispatch(&gimbal_fsm, gimbal_ev_update_e, NULL);
        gimbal_fsm_ctx.mode_last = mode;
        gimbal_fsm_ctx.posture_last = gimbal_fsm_ctx.posture;
    }
}

/*============================================
 *              函数
 *============================================*/
void AppGimbalInit(void)
{
    // ---- 1. DM 电机：注册 + 配置（量程必须与 DM 调试助手一致）----
    BSP_ASSERT_APP_CALL(DrvDMMotorRegister(&pitchdown_motor));
    BSP_ASSERT_APP_CALL(DrvDMMotorRegister(&pitchup_motor));
    BSP_ASSERT_APP_CALL(DrvDMMotorRegister(&yaw_motor));

    DrvDMMotorConfig_s pitchdown_motor_cfg = {
        .can_e = PITCHDOWN_MOTOR_CAN,
        .can_id = PITCHDOWN_MOTOR_CAN_ID,
        .master_id = PITCHDOWN_MOTOR_MASTER_ID,
        .pos_max = GIMBAL_DM_POS_MAX,
        .vel_range = GIMBAL_DM_VEL_RANGE,
        .t_range = GIMBAL_DM_T_RANGE,
        .reload_count = GIMBAL_DM_DAEMON_RELOAD_MS,
        .fault_action = DAEMON_FAULT_NONE,
        .timeout_ms = GIMBAL_DM_CAN_TIMEOUT_MS,
    };
    BSP_ASSERT_APP_CALL(DrvDMMotorConfig(&pitchdown_motor, &pitchdown_motor_cfg));

    DrvDMMotorConfig_s pitchup_motor_cfg = {
        .can_e = PITCHUP_MOTOR_CAN,
        .can_id = PITCHUP_MOTOR_CAN_ID,
        .master_id = PITCHUP_MOTOR_MASTER_ID,
        .pos_max = GIMBAL_DM_POS_MAX,
        .vel_range = GIMBAL_DM_VEL_RANGE,
        .t_range = GIMBAL_DM_T_RANGE,
        .reload_count = GIMBAL_DM_DAEMON_RELOAD_MS,
        .fault_action = DAEMON_FAULT_NONE,
        .timeout_ms = GIMBAL_DM_CAN_TIMEOUT_MS,
    };
    BSP_ASSERT_APP_CALL(DrvDMMotorConfig(&pitchup_motor, &pitchup_motor_cfg));

    DrvDMMotorConfig_s yaw_motor_cfg = {
        .can_e = YAW_MOTOR_CAN,
        .can_id = YAW_MOTOR_CAN_ID,
        .master_id = YAW_MOTOR_MASTER_ID,
        .pos_max = GIMBAL_DM_POS_MAX,
        .vel_range = GIMBAL_DM_VEL_RANGE,
        .t_range = GIMBAL_DM_T_RANGE,
        .reload_count = GIMBAL_DM_DAEMON_RELOAD_MS,
        .fault_action = DAEMON_FAULT_NONE,
        .timeout_ms = GIMBAL_DM_CAN_TIMEOUT_MS,
    };
    BSP_ASSERT_APP_CALL(DrvDMMotorConfig(&yaw_motor, &yaw_motor_cfg));

    /* ---- 2. 三轴控制核（lib_motor）：开环透传，只做反馈后处理 ----
     * 力矩由 axis 算出，控制核只负责 多圈累加 / 方向 / 速度低通。
     *   pitch：连续位置（DM 协议 ±π 回绕 → 软件累加成多圈）
     *   yaw  ：WRAP ±π、span = 0（单圈绝对位置，不做多圈累加，避免累计误差） */
    LibMotor_Config_s pitchdown_ctrl_cfg = {
        .loop_type = LIB_MOTOR_LOOP_OPEN,
        /* 输出方向 NORMAL：正力矩 = 关节位置增大（倒下→直立方向），与老代码同构。
         * 本车与老车不同的只有"重力模型符号"：轴控按 +gravity·cos(pos) 算，
         * 本车这个方向是往下压的，所以 PITCHDOWN_AXIS_GRAVITY 取负（见 app_parameter.h）。 */
        .motor_direction = LIB_MOTOR_DIRECTION_NORMAL,    // 输出方向
        .feedback_direction = LIB_MOTOR_DIRECTION_NORMAL, // 反馈方向
        .position_mode = LIB_MOTOR_POS_CONTINUOUS,
        .position_span = 2.0f * GIMBAL_DM_POS_MAX,
        .position_offset = 0.0f,
        .lpf_enable = LIB_MOTOR_LPF_ENABLE,
        .lpf_rc = GIMBAL_CTRL_LPF_RC,
        .current_lpf_rc = 0.0f,
        .speed_ma_enable = GIMBAL_CTRL_SPEED_MA_ENABLE,
        .dt_max = GIMBAL_CTRL_DT_MAX_S,
        .vofa_enable = 0,
    };

    LibMotor_Config_s pitchup_ctrl_cfg = pitchdown_ctrl_cfg;

    LibMotor_Config_s yaw_ctrl_cfg = {
        .loop_type = LIB_MOTOR_LOOP_OPEN,
        /* ⚠ 实车首上电务必架空确认转向：给正力矩时云台应逆时针（俯视）。
         * 若转向相反，必须把 motor_direction 和 feedback_direction **同时**改成
         * LIB_MOTOR_DIRECTION_REVERSE（只反一个会变正反馈，yaw 飞车）。 */
        .motor_direction = LIB_MOTOR_DIRECTION_NORMAL,
        .feedback_direction = LIB_MOTOR_DIRECTION_NORMAL,
        .position_mode = LIB_MOTOR_POS_WRAP,
        .angle_limit_min = -GIMBAL_DM_POS_MAX,
        .angle_limit_max = GIMBAL_DM_POS_MAX,
        .position_span = 0.0f, // 单圈绝对位置即 wrap 角，不做多圈累加
        .position_offset = 0.0f,
        .lpf_enable = LIB_MOTOR_LPF_ENABLE,
        .lpf_rc = GIMBAL_CTRL_LPF_RC,
        .current_lpf_rc = 0.0f,
        .speed_ma_enable = GIMBAL_CTRL_SPEED_MA_ENABLE,
        .dt_max = GIMBAL_CTRL_DT_MAX_S,
        .vofa_enable = 0,
    };

    BSP_ASSERT_APP_CALL(LibMotorRegister(&pitchdown_ctrl));
    BSP_ASSERT_APP_CALL(LibMotorRegister(&pitchup_ctrl));
    BSP_ASSERT_APP_CALL(LibMotorRegister(&yaw_ctrl));
    BSP_ASSERT_APP_CALL(LibMotorConfig(&pitchdown_ctrl, &pitchdown_ctrl_cfg));
    BSP_ASSERT_APP_CALL(LibMotorConfig(&pitchup_ctrl, &pitchup_ctrl_cfg));
    BSP_ASSERT_APP_CALL(LibMotorConfig(&yaw_ctrl, &yaw_ctrl_cfg));

    LibMotorEnable(&pitchdown_ctrl);
    LibMotorEnable(&pitchup_ctrl);
    LibMotorEnable(&yaw_ctrl);

    /* ---- 3. DM 协议使能 + 掉线重使能 ----
     * drv 层不持有使能状态，策略归 app：先发一次，掉线由 daemon 回调重发。
     * （STM 先上电、电机后上电时，电机没有反馈 → 判离线 → 回调重发，自然覆盖） */
    DrvDMMotorSendCmd(&pitchdown_motor, DRV_DM_CMD_MOTOR_MODE);
    DrvDMMotorSendCmd(&pitchup_motor, DRV_DM_CMD_MOTOR_MODE);
    DrvDMMotorSendCmd(&yaw_motor, DRV_DM_CMD_MOTOR_MODE);

    Daemon_Config_s pitchdown_daemon_cfg = {
        .reload_count = GIMBAL_DM_DAEMON_RELOAD_MS,
        .fault_action = DAEMON_FAULT_NONE,
        .callback = GimbalDMMotorReenable,
        .owner_id = &pitchdown_motor,
    };
    Daemon_Config_s pitchup_daemon_cfg = {
        .reload_count = GIMBAL_DM_DAEMON_RELOAD_MS,
        .fault_action = DAEMON_FAULT_NONE,
        .callback = GimbalDMMotorReenable,
        .owner_id = &pitchup_motor,
    };
    Daemon_Config_s yaw_daemon_cfg = {
        .reload_count = GIMBAL_DM_DAEMON_RELOAD_MS,
        .fault_action = DAEMON_FAULT_NONE,
        .callback = GimbalDMMotorReenable,
        .owner_id = &yaw_motor,
    };
    DaemonConfig(pitchdown_motor.daemon, &pitchdown_daemon_cfg);
    DaemonConfig(pitchup_motor.daemon, &pitchup_daemon_cfg);
    DaemonConfig(yaw_motor.daemon, &yaw_daemon_cfg);

    /* ---- 4. 三轴轴控（axis_pid_lite）----
     * 阶段由 XXX_AXIS_STAGE 决定：pitchdown FIXED_TORQUE（app 层速度环），
     * pitchup TUNE（正弦激励整定 PID），yaw FIXED_TORQUE（零力矩）。
     * 重力模型角 = state.position = 世界系连杆角，所以前馈里不用再补基座姿态。 */
    AxisPidLite_Init_Config_s pitchup_axis_cfg = {
        .stage = PITCHUP_AXIS_STAGE,
        .delay_ms = GIMBAL_AXIS_DELAY_MS,
        /* 轴控 VOFA：块起始通道见 app_parameter.h 的 PITCH_VOFA_*（基块 12 + 位置环 6 + 速度环 6） */
        .vofa_enable = PITCH_VOFA_ENABLE,
        .vofa_base_ch = PITCH_VOFA_BASE_CH,
        .vofa_pos_pid_base_ch = PITCH_VOFA_POS_BASE_CH,
        .vofa_vel_pid_base_ch = PITCH_VOFA_VEL_BASE_CH,
        /* TUNE 阶段的正弦激励（位置/速度/加速度参考都由它生成） */
        .sine_params =
            {
                .freq = PITCHUP_TUNE_FREQ_HZ,
                .amplitude = PITCHUP_TUNE_AMP_RAD,
            },

        .params =
            {
                .gear_ratio = GIMBAL_AXIS_GEAR_RATIO,
                .gravity = PITCHUP_AXIS_GRAVITY,
                .inertia = PITCHUP_AXIS_INERTIA,
            },
        .pos_pid = {.kp = PITCHUP_POS_KP},
        .vel_pid =
            {
                .kp = PITCHUP_VEL_KP,
                .ki = PITCHUP_VEL_KI,
                .integral_limit = PITCHUP_VEL_I_LIMIT,
                .coef_a = 0.6f, // 变速积分：0.2~0.8 rad/s 线性减弱
                .coef_b = 0.2f, // |e| ≤ 0.2 rad/s 全积分
                .config_mask = PID_ENABLE_INTEGRAL_LIMIT | PID_ENABLE_TRAPEZOID_INTEGRAL | PID_ENABLE_CHANGING_INTEGRATION,
            },
        .dt_max = GIMBAL_CTRL_DT_MAX_S,
    };
    BSP_ASSERT_APP_CALL(AxisPidLiteInit(&pitchup_axis, &pitchup_axis_cfg));

    AxisPidLite_Init_Config_s pitchdown_axis_cfg = {
        .stage = PITCHDOWN_AXIS_STAGE, // 老代码下 pitch 一直用这个阶段
        .delay_ms = GIMBAL_AXIS_DELAY_MS,
        .vofa_enable = 0,
        .params =
            {
                .gear_ratio = GIMBAL_AXIS_GEAR_RATIO,
                .gravity = PITCHDOWN_AXIS_GRAVITY,
                .inertia = PITCHDOWN_AXIS_INERTIA,
            },
        .pos_pid = {.kp = 2.0f}, // FIXED_TORQUE 下不参与闭环，占位
        .vel_pid = {.kp = 2.0f},
        .dt_max = GIMBAL_CTRL_DT_MAX_S,
    };
    BSP_ASSERT_APP_CALL(AxisPidLiteInit(&pitchdown_axis, &pitchdown_axis_cfg));

    AxisPidLite_Init_Config_s yaw_axis_cfg = {
        .stage = YAW_AXIS_STAGE, // TODO 闭环时改 AXIS_LITE_STAGE_NORMAL
        .delay_ms = GIMBAL_AXIS_DELAY_MS,
        .vofa_enable = YAW_VOFA_ENABLE,
        .vofa_base_ch = YAW_VOFA_BASE_CH,
        .vofa_pos_pid_base_ch = YAW_VOFA_POS_BASE_CH,
        .vofa_vel_pid_base_ch = YAW_VOFA_VEL_BASE_CH,
        /* TUNE 阶段的正弦激励（位置/速度/加速度参考都由它生成） */
        .sine_params =
            {
                .freq = YAW_TUNE_FREQ_HZ,
                .amplitude = YAW_TUNE_AMP_RAD,
            },
        .params =
            {
                .gear_ratio = GIMBAL_AXIS_GEAR_RATIO,
                .gravity = YAW_AXIS_GRAVITY,
                .inertia = YAW_AXIS_INERTIA,
            },
        .pos_pid = {.kp = YAW_POS_KP},
        .vel_pid =
            {
                .kp = YAW_VEL_KP,
                .ki = YAW_VEL_KI,
                .integral_limit = YAW_VEL_I_LIMIT,
                .config_mask = PID_ENABLE_INTEGRAL_LIMIT | PID_ENABLE_TRAPEZOID_INTEGRAL,
            },
        .error_normalize_range = 2.0f * M_PI, // 环绕轴：误差 wrap 到 [-π, π)
        .error_normalize_enable = 1,
        .dt_max = GIMBAL_CTRL_DT_MAX_S,
    };
    BSP_ASSERT_APP_CALL(AxisPidLiteInit(&yaw_axis, &yaw_axis_cfg));

    /* ---- 4.5 IMU 安装变换（IMU 系 → 基座系）----
     * 三个轴方向见 robot_def.h；杆臂 pos = 0（IMU 在基座原点附近，暂不补杆臂）。
     * alpha 本阶段不用（零力矩），滤波/限幅都关。 */
    LibImuTransform_Config_s imu_itf_cfg = {
        .pos = {.x = 0.0f, .y = 0.0f, .z = 0.0f},
        .x_axis = GIMBAL_IMU_AXIS_X,
        .y_axis = GIMBAL_IMU_AXIS_Y,
        .z_axis = GIMBAL_IMU_AXIS_Z,
    };
    BSP_ASSERT_APP_CALL(LibImuTransformInit(&s_imu_itf, &imu_itf_cfg));

    // ---- 5. IMU：BMI088 + 卡尔曼（注册子模块，Config 时配置硬件）----
    BSP_ASSERT_APP_CALL(BMI088KalmanRegister(&bmi088));
    BMI088Kalman_Config_s bmi088_cfg = {
        .imu =
            {
                .spi_e = SPI_BMI088,
                .cs_acc_e = GPIO_BMI088_CS_ACCEL,
                .cs_gyro_e = GPIO_BMI088_CS_GYRO,
                .int_acc_e = GPIO_BMI088_INT_ACCEL,
                .int_gyro_e = GPIO_BMI088_INT_GYRO,
                .daemon_reload = 20,
                .daemon_fault = DAEMON_FAULT_NONE,
                .acc_range = BMI088_ACC_RANGE_3G,     // ±3g：云台不会有大加速度，取最小量程换分辨率
                .acc_bwp = BMI088_ACC_BWP_NORMAL,     // 正常带宽
                .acc_odr = BMI088_ACC_ODR_400,        // 只做低频倾角校正，够用
                .gyro_range = BMI088_GYRO_RANGE_2000, // ±2000dps，留余量避免大机动削顶
                .gyro_conf = BMI088_GYRO_CONF_1000_116,
                .work_mode = BMI088_MODE_INT, // DRDY 中断驱动读取
                .spi_mode = BSP_DMA_MODE,     // INT 模式只能用 IT/DMA（BLOCK 会被 Config 拒绝）
                .spi_timeout_ms = 10,
            },
        .calib = &s_bmi088_calib,
        /* KF 噪声：q_tilt 大 → 跟陀螺；r_tilt 大 → acc 只做慢速绝对定姿。
         * TODO 抗底盘加减速：参考老代码把 bias_est_disable 置 1、r_tilt 放大到 0.4，
         *      并加底盘加速度门控（需要 cmd2gimbal 帧带 chassis_vx/vy）。 */
        .q_tilt = 1e-5f,
        .q_bias = 0.0f,
        .r_tilt = 4e-2f,
        .bias_est_disable = 0,
        .dt_max = GIMBAL_CTRL_DT_MAX_S,
        .temp_lpf_alpha = 0.01f,
        .vofa_enable = 0,
    };
    BSP_ASSERT_APP_CALL(BMI088KalmanConfig(&bmi088, &bmi088_cfg));

    // ---- 6. 云台状态机：上电先「失能」，等 cmd 第一帧模式再换档 ----
    LibFsmTableConfig_s gimbal_fsm_cfg = {
        .initial_state = GIMBAL_STATE_DISABLE_e,
        .transitions = gimbal_fsm_table,
        .transition_count = sizeof(gimbal_fsm_table) / sizeof(gimbal_fsm_table[0]),
        .state_actions = NULL, // 暂无进入/退出动作
        .state_count = 0,
        .ctx = &gimbal_fsm_ctx,
        .trace_fn = NULL,
    };
    LibFsmTableInit(&gimbal_fsm, &gimbal_fsm_cfg);
    LibFsmTableStart(&gimbal_fsm);
}

void AppGimbalRun(float dt, uint64_t time_stamp)
{
    const float dt_s = dt * 0.001f; // APP_TASK_DEF 的 dt 是 ms，控制核/轴控要秒

    /* 周期重发使能（老代码同一策略）：只发一次时，电机晚于 STM 上电会永远收不到 MIT 命令。
     * 无条件按固定周期重发，不依赖 daemon 在线状态；与离线回调的重发并存，最多多发几帧。 */
    if ((time_stamp - gimbal_enable_last_ms) >= (uint64_t)GIMBAL_ENABLE_RESEND_MS)
    {
        gimbal_enable_last_ms = time_stamp;
        DrvDMMotorSendCmd(&pitchdown_motor, DRV_DM_CMD_MOTOR_MODE);
        DrvDMMotorSendCmd(&pitchup_motor, DRV_DM_CMD_MOTOR_MODE);
        DrvDMMotorSendCmd(&yaw_motor, DRV_DM_CMD_MOTOR_MODE);
    }

    // ---- 1. 接收 cmd 消息（队列每拍取空，非阻塞；队列空时保留上一拍数据）----
    xQueueReceive(cmd2gimbal_queue_handle, &gimbal_cmd2gimbal_data, 0);

    /* ---- 2. 电机反馈：协议原始量 → lib_motor 后处理（多圈 / 方向 / 低通） ----
     * 同一帧按 timestamp_us 去重，不会重复滤波 / 累圈；失能期间也每拍喂，
     * 手动转动后位置保持连续。 */
    const DrvDMMotorData_s pitchdown_data = DrvDMMotorGetData(&pitchdown_motor);
    const DrvDMMotorData_s pitchup_data = DrvDMMotorGetData(&pitchup_motor);
    const DrvDMMotorData_s yaw_data = DrvDMMotorGetData(&yaw_motor);

    const LibMotorFeedback_s pitchdown_fb = {
        .position = pitchdown_data.position,
        .speed = pitchdown_data.speed,
        .current = pitchdown_data.torque, // 最内环语义是电流；DM 这里喂扭矩
        .timestamp_us = pitchdown_data.timestamp_us,
    };
    const LibMotorFeedback_s pitchup_fb = {
        .position = pitchup_data.position,
        .speed = pitchup_data.speed,
        .current = pitchup_data.torque,
        .timestamp_us = pitchup_data.timestamp_us,
    };
    const LibMotorFeedback_s yaw_fb = {
        .position = yaw_data.position,
        .speed = yaw_data.speed,
        .current = yaw_data.torque,
        .timestamp_us = yaw_data.timestamp_us,
    };

    // ref = 0：开环下只走反馈后处理（本拍算完给定后会再喂一次真正的 setref）
    (void)LibMotorSetRef(&pitchdown_ctrl, 0.0f, &pitchdown_fb, dt_s);
    (void)LibMotorSetRef(&pitchup_ctrl, 0.0f, &pitchup_fb, dt_s);
    (void)LibMotorSetRef(&yaw_ctrl, 0.0f, &yaw_fb, dt_s);

    // ---- 3. 关节/姿态反馈解算 ----
    gimbal_pitchdown_pos = (float)pitchdown_ctrl.data.position;
    /* 上 pitch 相对下 pitch 的关节角（两轴串联，与老代码同一算法：数据源换成处理后的量） */
    gimbal_pitchup_pos = (float)((pitchup_ctrl.data.position - (double)pitchup_position_0) - (pitchdown_ctrl.data.position - (double)pitchdown_position_min));

    /* yaw 相对底盘前进方向的夹角 θ（编码器关节角，不是世界系航向）：
     * ① 倒下许可要用它；② 底盘跟随的目标偏角也用它。
     * 机械零位：对正时 yaw 原始位置 = 1.762 rad（见 robot_def.h 的 chassis_gimbal_offset）。 */
    gimbal_yaw_rel = Lib_Math_WrapAngleNegPIToPI((float)yaw_ctrl.data.position - chassis_gimbal_offset);
    const uint8_t yaw_aligned =
        ((Lib_Math_Fabs(gimbal_yaw_rel) < GIMBAL_YAW_ALIGN_EPS) && (Lib_Math_Fabs(yaw_ctrl.data.speed) < GIMBAL_YAW_ALIGN_SPEED)) ? 1u : 0u;

    // ---- 4. IMU 姿态：读数据 → 标定修正 → KF（全在 drvlib 内部）----
    BMI088KalmanUpdate(&bmi088);
    const BMI088Kalman_Data_t imu_data = BMI088KalmanGetData(&bmi088);
    gimbal_imu_roll = imu_data.euler.roll;
    gimbal_imu_pitch = imu_data.euler.pitch;
    gimbal_imu_yaw = imu_data.euler.yaw;

    /* IMU → 基座：lib_imu_transform 按安装矩阵把陀螺/加速度换到基座系（含杆臂补偿项） */
    const LibImuTransform_Input_s imu_itf_in = {
        .gyro = {.x = imu_data.gyro[0], .y = imu_data.gyro[1], .z = imu_data.gyro[2]},
        .acc = {.x = imu_data.acc[0], .y = imu_data.acc[1], .z = imu_data.acc[2]},
        .dt = imu_data.dt,
        .valid = imu_data.valid,
    };
    LibImuTransform_Output_s imu_itf_out;
    (void)LibImuTransformUpdate(&s_imu_itf, &imu_itf_in, &imu_itf_out);

    /* 基座姿态：v_world = R_wb_imu·v_imu、v_imu = R_{基座←IMU}⁻¹·v_base
     *   ⇒ R_wb_base = R_wb_imu · R_{基座→IMU} = R_wb_imu · rotᵀ
     * lib_imu_transform 的 rot 是 IMU→基座（v_base = rot·v_imu），所以这里要转置。
     * 取出基座 ZYX 角：pitch 正 = 低头，yaw 逆时针为正。 */
    const matrix3_t r_wb_imu = Lib_Math_Mat3Mul(Lib_Math_Mat3RotationZ(imu_data.euler.yaw),
                                                Lib_Math_Mat3Mul(Lib_Math_Mat3RotationY(imu_data.euler.pitch), Lib_Math_Mat3RotationX(imu_data.euler.roll)));
    const matrix3_t r_wb_base = Lib_Math_Mat3Mul(r_wb_imu, Lib_Math_Mat3Transpose(s_imu_itf.rot));

    gimbal_base_pitch =
        Lib_Math_Atan2(-r_wb_base.data[2][0], Lib_Math_Sqrt(r_wb_base.data[2][1] * r_wb_base.data[2][1] + r_wb_base.data[2][2] * r_wb_base.data[2][2]));
    gimbal_base_roll = Lib_Math_Atan2(r_wb_base.data[2][1], r_wb_base.data[2][2]);
    gimbal_base_yaw = Lib_Math_Atan2(r_wb_base.data[1][0], r_wb_base.data[0][0]);

    /* 基座欧拉角速率（陀螺已在 lib 里换到基座系）：
     *   θ̇ = cosφ·ωy − sinφ·ωz，ψ̇ = (sinφ·ωy + cosφ·ωz)/cosθ */
    float sr_b, cr_b;
    Lib_Math_SinCos(gimbal_base_roll, &sr_b, &cr_b);
    const float cp_b = Lib_Math_Cos(gimbal_base_pitch);
    gimbal_base_pitch_rate = cr_b * imu_itf_out.gyro.y - sr_b * imu_itf_out.gyro.z;
    gimbal_base_yaw_rate = (cp_b > 0.1f) ? ((sr_b * imu_itf_out.gyro.y + cr_b * imu_itf_out.gyro.z) / cp_b) : 0.0f;

    /* pitchup 末端连杆的世界系 pitch（与 gimbal_base_pitch 同向：**正 = 低头**，0 = 世界水平）：
     *   p = gimbal_pitchup_pos − PITCH_POS_ZERO_OFFSET   （末端相对基座角，向上为正）
     *       上 pitch 编码器读数里带着下 pitch 的转角，(u−U0)−(d−Dmin) 已把它减掉
     *   gimbal_pitchup_world_pitch     = gimbal_base_pitch − p
     *   gimbal_pitchup_world_pitch_vel = gimbal_base_pitch_rate − ṗ，ṗ = 上电机速度 − 下电机速度 */
    gimbal_pitchup_world_pitch = gimbal_base_pitch - (gimbal_pitchup_pos - PITCH_POS_ZERO_OFFSET);
    gimbal_pitchup_world_pitch_vel = gimbal_base_pitch_rate - (float)(pitchup_ctrl.data.speed - pitchdown_ctrl.data.speed);

    /* 下 pitch 连杆的世界系角/角速度（下 pitch 的重力模型角与闭环位置反馈都用它）：
     *   关节位置线性映射到连杆相对基座角（34.053° @ min ↔ 73.731° @ max），再扣基座 pitch */
    gimbal_pitchdown_link_scale = (pitchdown_link_angle_max - pitchdown_link_angle_min) / (pitchdown_position_max - pitchdown_position_min);
    const float pitchdown_link_rel = pitchdown_link_angle_min + (gimbal_pitchdown_pos - pitchdown_position_min) * gimbal_pitchdown_link_scale;
    gimbal_pitchdown_link_angle = pitchdown_link_rel - gimbal_base_pitch;
    gimbal_pitchdown_link_angle_rate = gimbal_pitchdown_link_scale * pitchdown_ctrl.data.speed - gimbal_base_pitch_rate;

    /* 回传 cmd 仍用 cmd 的约定（pitch_x 向上为正、0 = 世界水平），故取反 */
    const float pitch_up_cmd = -gimbal_pitchup_world_pitch;
    const float pitch_vel_up_cmd = -gimbal_pitchup_world_pitch_vel;

    /* ---- 5. 轴控反馈输入 ----
     * pitch 用 lib_motor 处理后的关节量；yaw 用**基座**世界系量（编码器给的是相对底盘角，
     * 底盘自转/被推动时不是真实指向，控世界系航向必须用世界系反馈）。 */
    /* 两轴都用**世界系位置**：重力前馈的 cos 和闭环位置反馈都是它（含基座姿态/串联补偿） */
    const AxisLiteState_s pitchdown_state = {
        .position = gimbal_pitchdown_link_angle,   // 下连杆世界系角（向上为正）
        .speed = gimbal_pitchdown_link_angle_rate, // 世界系角速度
        .torque = pitchdown_ctrl.data.current,
    };
    const AxisLiteState_s pitchup_state = {
        .position = pitch_up_cmd,  // 末端连杆世界系 pitch（向上为正）
        .speed = pitch_vel_up_cmd, // 世界系 pitch 角速度
        .torque = pitchup_ctrl.data.current,
    };
    const AxisLiteState_s yaw_state = {
        .position = gimbal_base_yaw,
        .speed = gimbal_base_yaw_rate,
        .torque = yaw_ctrl.data.current, // 编码器侧只用于监控
    };

    // ---- 6. 状态机：cmd 模式（目标姿态）+ 下 pitch 位置（实际姿态） ----
    GimbalFsmUpdate(gimbal_cmd2gimbal_data.mode, gimbal_pitchdown_pos);
    gimbal_state = (gimbal_state_e)LibFsmTableCurrent(&gimbal_fsm);

    /* 倒下许可：hole 档且 yaw 与底盘对正后锁存；离开 hole 档重新解禁。
     * 一旦锁存，中途 θ 抖动/底盘被挡住也继续把倒下走完，避免停在半路。 */
    if (GIMBAL_MODE_HOLE != gimbal_cmd2gimbal_data.mode)
    {
        gimbal_fall_permitted = 0;
    }
    else if (yaw_aligned)
    {
        gimbal_fall_permitted = 1;
    }

    /* 失能之外三轴都参与闭环 */
    const uint8_t pitch_on = (GIMBAL_STATE_DISABLE_e != gimbal_state) ? 1u : 0u;
    const uint8_t yaw_on = (GIMBAL_STATE_DISABLE_e != gimbal_state) ? 1u : 0u;

    /* 状态切换时把姿态设定值锚在当前实测位置，避免 target 从旧状态残留值跳变 */
    if (gimbal_state != gimbal_state_last)
    {
        pitchdown_posture_ref = gimbal_pitchdown_pos;
        pitchup_posture_ref = gimbal_pitchup_pos;
        gimbal_state_last = gimbal_state;
    }

    pitchup_motor_setref = 0.0f;
    pitchdown_motor_setref = 0.0f;
    yaw_motor_setref = 0.0f;

    // ---- 7. 三轴给定 ----
    if (pitch_on)
    {
        const float slew_max = GIMBAL_POSTURE_SLEW_RATE * dt_s;
        float pitchdown_step = 0.0f;
        float pitchup_step = 0.0f;
        uint8_t pitchup_use_cmd = 0;

        switch (gimbal_state)
        {
        case GIMBAL_STATE_RISING_e:
        case GIMBAL_STATE_STAND_e:
            pitchdown_step = GimbalSlewStep(&pitchdown_posture_ref, pitchdown_position_max, slew_max);
            pitchup_use_cmd = 1;
            break;

        case GIMBAL_STATE_FALLING_e:
            if (gimbal_fall_permitted)
            {
                pitchdown_step = GimbalSlewStep(&pitchdown_posture_ref, pitchdown_position_min, slew_max);
                pitchup_step = GimbalSlewStep(&pitchup_posture_ref, 0.0f, slew_max);
            }
            break; // 未对正：ref 保持进入 falling 时的位置

        case GIMBAL_STATE_LYING_e:
            pitchdown_step = GimbalSlewStep(&pitchdown_posture_ref, pitchdown_position_min, slew_max);
            pitchup_step = GimbalSlewStep(&pitchup_posture_ref, 0.0f, slew_max);
            break;

        case GIMBAL_STATE_DISABLE_e:
        default:
            break;
        }

        // setref-pitchdown：位置/速度给定同样换到世界系（与 state 同口径；FIXED_TORQUE 下不参与闭环）
        gimbal_pitchdown_ref = (AxisLiteRef_s){
            .position = pitchdown_link_angle_min + (pitchdown_posture_ref - pitchdown_position_min) * gimbal_pitchdown_link_scale - gimbal_base_pitch,
            .speed = ((dt_s > 0.0f) ? (gimbal_pitchdown_link_scale * pitchdown_step / dt_s) : 0.0f) - gimbal_base_pitch_rate,
            .acceleration = 0.0f,
        };
        /* 重力前馈由轴控算：模型角就是 state.position = 下连杆世界系角 */
        gimbal_pitchdown_ff = AxisPidLiteCalculate(&pitchdown_axis, &pitchdown_state, &gimbal_pitchdown_ref);
        gimbal_pitchdown_v_ref = 0.0f;
        gimbal_pitchdown_vel_term = 0.0f;
        gimbal_pitchdown_bias_term = 0.0f;

        if (GIMBAL_STATE_LYING_e == gimbal_state)
        {
            /* 已倒下：松劲，靠自重/机械限位停住 */
            gimbal_pitchdown_ff = 0.0f;
        }
        else
        {
            /* 速度闭环：只在上升/下降阶段参与（给定 ±SLEW_RATE；falling 未许可时给 0，
             * 速度环只剩阻尼）。 */
            if ((GIMBAL_STATE_RISING_e == gimbal_state) || (GIMBAL_STATE_FALLING_e == gimbal_state))
            {
                /* 世界系速度给定：姿态斜坡是关节系 SLEW_RATE，换世界系要乘斜率、再扣基座 pitch 速率 */
                if (GIMBAL_STATE_RISING_e == gimbal_state)
                {
                    gimbal_pitchdown_v_ref = GIMBAL_POSTURE_SLEW_RATE * gimbal_pitchdown_link_scale;
                }
                else if (gimbal_fall_permitted)
                {
                    gimbal_pitchdown_v_ref = -GIMBAL_POSTURE_SLEW_RATE * gimbal_pitchdown_link_scale;
                }
                gimbal_pitchdown_v_ref -= gimbal_base_pitch_rate;
                gimbal_pitchdown_vel_term = GIMBAL_PITCHDOWN_VEL_KV * (gimbal_pitchdown_v_ref - pitchdown_state.speed);
            }

            // 最高点锁定：补偿重力前馈残差
            if (GIMBAL_STATE_STAND_e == gimbal_state)
            {
                gimbal_pitchdown_bias_term += GIMBAL_PITCHDOWN_TORQUE_BIAS;
            }
        }
        pitchdown_motor_setref = gimbal_pitchdown_ff + gimbal_pitchdown_vel_term + gimbal_pitchdown_bias_term;

        // setref-pitchup
        gimbal_pitchup_ref = (AxisLiteRef_s){0};
        if (pitchup_use_cmd)
        {
            /* 立起/直立：cmd 给的就是世界系 pitch（向上为正、0 = 世界水平），直接作参考，
             * 速度/加速度也直接是世界系前馈。限位 PITCH_POS_LIMIT_* 是"相对基座"的，
             * 换世界系要整体平移 base_pitch：
             *   world ∈ [PITCH_POS_LIMIT_MIN − base_pitch, PITCH_POS_LIMIT_MAX − base_pitch] */
            const float pitch_world_raw = gimbal_cmd2gimbal_data.pitch_x;
            const float pitch_world_min = PITCH_POS_LIMIT_MIN - gimbal_base_pitch;
            const float pitch_world_max = PITCH_POS_LIMIT_MAX - gimbal_base_pitch;
            const float pitch_world_cmd = Lib_Math_Clamp(pitch_world_raw, pitch_world_min, pitch_world_max);
            gimbal_pitchup_ref.position = pitch_world_cmd;
            gimbal_pitchup_ref.speed = gimbal_cmd2gimbal_data.pitch_v;
            gimbal_pitchup_ref.acceleration = gimbal_cmd2gimbal_data.pitch_a;
            /* 顶到限位且前馈仍朝界外：清零，避免持续顶死机械限位（与规划器一致） */
            if ((pitch_world_raw != pitch_world_cmd) && (((pitch_world_raw > pitch_world_cmd) && (gimbal_pitchup_ref.speed > 0.0f)) ||
                                                         ((pitch_world_raw < pitch_world_cmd) && (gimbal_pitchup_ref.speed < 0.0f))))
            {
                gimbal_pitchup_ref.speed = 0.0f;
                gimbal_pitchup_ref.acceleration = 0.0f;
            }
        }
        else
        {
            // 姿态过渡/倒下保持：pitchup_posture_ref 是内部关节坐标 x = p + ZERO（向上为正），
            // 换世界系 world = x − ZERO − base_pitch；速度同样扣基座 pitch 速率
            gimbal_pitchup_ref.position = pitchup_posture_ref - PITCH_POS_ZERO_OFFSET - gimbal_base_pitch;
            gimbal_pitchup_ref.speed = ((dt_s > 0.0f) ? (pitchup_step / dt_s) : 0.0f) - gimbal_base_pitch_rate;
            gimbal_pitchup_ref.acceleration = 0.0f;
        }
        /* 重力前馈由轴控算：模型角就是 state.position = 末端连杆世界系 pitch */
        pitchup_motor_setref = AxisPidLiteCalculate(&pitchup_axis, &pitchup_state, &gimbal_pitchup_ref);
        gimbal_pitchup_ff = pitchup_axis.params.gravity_ff;

        /* 上 pitch 单向耦合：只在最高点锁定且上 pitch 出负力矩时生效（本阶段系数 0） */
        if ((GIMBAL_STATE_STAND_e == gimbal_state) && (pitchup_motor_setref < 0.0f))
        {
            pitchdown_motor_setref += -pitchup_motor_setref * PITCH_UP2DOWN_KP;
        }
    }

    // setref-yaw：外部设定值来自 cmd（世界系 yaw）
    if (yaw_on)
    {
        gimbal_yaw_ref = (AxisLiteRef_s){
            .position = gimbal_cmd2gimbal_data.yaw_x,
            .speed = gimbal_cmd2gimbal_data.yaw_v,
            .acceleration = gimbal_cmd2gimbal_data.yaw_a,
        };

        /* 过洞（立起中/倒下中/已倒下）：yaw 必须保持在可折叠位，按机械标定的原始 yaw 位置窗口限幅。
         * 标定值（robot_def.h）是 **yaw 原始 position** 的上下限，换成相对底盘角 θ：
         *   θ ∈ [offset_min − offset + margin, offset_max − offset − margin]
         * 再换算到世界系：底盘朝向 = gimbal_base_yaw − θ，窗口跟着底盘走。
         * 用 wrap 后的最短路径夹，避免 ±π 边界跳变。 */
        const uint8_t yaw_in_hole =
            ((GIMBAL_STATE_RISING_e == gimbal_state) || (GIMBAL_STATE_FALLING_e == gimbal_state) || (GIMBAL_STATE_LYING_e == gimbal_state)) ? 1u : 0u;
        gimbal_yaw_limit_active = (float)yaw_in_hole;
        if (yaw_in_hole)
        {
            /* 底盘朝向估计：只在基本不受力时更新（编码器与 IMU 之间传动有柔性，
             * 出力时会偏，窗口就跟着力矩抖 → 目标追着抖 → 撞限位后"反弹"） */
            if ((gimbal_yaw_chassis_valid == 0u) || (Lib_Math_Fabs(gimbal_yaw_out) < GIMBAL_YAW_CHASSIS_LOAD_NM))
            {
                gimbal_yaw_chassis_est = gimbal_base_yaw - gimbal_yaw_rel;
                gimbal_yaw_chassis_valid = 1;
            }

            const float yaw_theta_min = chassis_gimbal_offset_min - chassis_gimbal_offset + chassis_gimbal_offset_margin;
            const float yaw_theta_max = chassis_gimbal_offset_max - chassis_gimbal_offset - chassis_gimbal_offset_margin;
            const float yaw_chassis = gimbal_yaw_chassis_est;
            gimbal_yaw_limit_min = yaw_chassis + yaw_theta_min;
            gimbal_yaw_limit_max = yaw_chassis + yaw_theta_max;
            const float yaw_err_cmd = Lib_Math_WrapAngleNegPIToPI(gimbal_yaw_ref.position - yaw_chassis);
            const float yaw_err_limited = Lib_Math_Clamp(yaw_err_cmd, yaw_theta_min, yaw_theta_max);
            gimbal_yaw_ref.position = yaw_chassis + yaw_err_limited;

            /* 当前位置（输出侧、相对底盘）：已在窗口外 → 给回窗口的速度前馈；
             * 在窗口内但 cmd 顶在界外 → 前馈清零，避免持续顶死。 */
            const float yaw_theta_now = Lib_Math_WrapAngleNegPIToPI(gimbal_base_yaw - yaw_chassis);
            if (yaw_theta_now < yaw_theta_min)
            {
                gimbal_yaw_ref.speed = GIMBAL_YAW_WINDOW_RETURN_SPEED;
            }
            else if (yaw_theta_now > yaw_theta_max)
            {
                gimbal_yaw_ref.speed = -GIMBAL_YAW_WINDOW_RETURN_SPEED;
            }
            else if ((yaw_err_cmd != yaw_err_limited) &&
                     (((yaw_err_cmd > yaw_err_limited) && (gimbal_yaw_ref.speed > 0.0f)) || ((yaw_err_cmd < yaw_err_limited) && (gimbal_yaw_ref.speed < 0.0f))))
            {
                gimbal_yaw_ref.speed = 0.0f;
                gimbal_yaw_ref.acceleration = 0.0f;
            }
        }
        else
        {
            gimbal_yaw_limit_min = 0.0f;
            gimbal_yaw_limit_max = 0.0f;
            gimbal_yaw_chassis_valid = 0;
        }

        yaw_motor_setref = AxisPidLiteCalculate(&yaw_axis, &yaw_state, &gimbal_yaw_ref);
    }

    // ---- 8. 下发：经 lib_motor 方向修正后写 DM 电机 ----
    /* 按轴力矩硬上限（要调哪个轴就先在 app_parameter.h 放开它的上限）。 */
    pitchdown_motor_setref = Lib_Math_Clamp(pitchdown_motor_setref, -GIMBAL_PITCHDOWN_TORQUE_MAX, GIMBAL_PITCHDOWN_TORQUE_MAX);
    pitchup_motor_setref = Lib_Math_Clamp(pitchup_motor_setref, -GIMBAL_PITCHUP_TORQUE_MAX, GIMBAL_PITCHUP_TORQUE_MAX);
    yaw_motor_setref = Lib_Math_Clamp(yaw_motor_setref, -GIMBAL_YAW_TORQUE_MAX, GIMBAL_YAW_TORQUE_MAX);

    gimbal_pitchup_out = LibMotorSetRef(&pitchup_ctrl, pitchup_motor_setref, &pitchup_fb, dt_s);
    gimbal_pitchdown_out = LibMotorSetRef(&pitchdown_ctrl, pitchdown_motor_setref, &pitchdown_fb, dt_s);
    gimbal_yaw_out = LibMotorSetRef(&yaw_ctrl, yaw_motor_setref, &yaw_fb, dt_s);

    const float pitchup_out = gimbal_pitchup_out;
    const float pitchdown_out = gimbal_pitchdown_out;
    const float yaw_out = gimbal_yaw_out;

    DrvDMMotorSetRef(&pitchup_motor, pitchup_out);
    DrvDMMotorSetRef(&pitchdown_motor, pitchdown_out);
    DrvDMMotorSetRef(&yaw_motor, yaw_out);
    DrvDMMotorSend(&pitchdown_motor);
    DrvDMMotorSend(&pitchup_motor);
    DrvDMMotorSend(&yaw_motor);

    // ---- 9. 回传云台反馈给 cmd ----
    /* 坐标系与 cmd 一致：
     *   pitch_position / pitch_vel ：上 pitch 世界系指向（向上为正，0 = 世界水平，抬头增大）
     *   yaw_position / yaw_vel     ：**基座**世界系航向/角速度（安装矩阵换算后，与 yaw 轴控制同源）
     *   yaw_motor_position / _vel  ：yaw 编码器关节角（cmd 用 `− chassis_gimbal_offset` 算 θ）
     *   pitch_down_position        ：下 pitch 关节位置（cmd/视觉看位姿） */
    gimbal_app2cmd_data.state = gimbal_state;
    gimbal_app2cmd_data.pitch_position = pitch_up_cmd;
    gimbal_app2cmd_data.pitch_vel = pitch_vel_up_cmd;
    gimbal_app2cmd_data.yaw_position = gimbal_base_yaw;
    gimbal_app2cmd_data.yaw_vel = gimbal_base_yaw_rate;
    gimbal_app2cmd_data.pitch_down_position = gimbal_pitchdown_pos;
    gimbal_app2cmd_data.yaw_motor_position = (float)yaw_ctrl.data.position;
    gimbal_app2cmd_data.yaw_motor_vel = yaw_ctrl.data.speed;
    xQueueOverwrite(gimbal2cmd_queue_handle, &gimbal_app2cmd_data);

#if (GIMBAL_VOFA_ENABLE == 0) && ((PITCH_VOFA_ENABLE != 0) || (YAW_VOFA_ENABLE != 0))
    /* 轴控 VOFA 是唯一发送者：通道已由 AxisPidLiteCalculate 写好，这里发一帧 */
    VofaSend();
#endif

#if GIMBAL_VOFA_ENABLE
    /* ---- VOFA 调试（CH1~CH25）：**yaw 限幅/跟踪**为主 ----
     * 过洞/立起中时 yaw 被限制在可折叠窗口里（robot_def.h 的 chassis_gimbal_offset_min/max）：
     *   CH9/CH10 是窗口的世界系上下界，CH3 是夹紧后的参考，CH5 是 cmd 原始目标，
     *   CH7 是原始 yaw 关节角 θ（对正 = 0），CH11 = 限幅是否生效。
     * 排查"限幅不生效"：看 CH11 是否 1（状态不对就不限幅）、CH7 是否已在窗口内
     * （θ 应在 [offset_min−offset+margin, offset_max−offset−margin]）、CH3 是否等于 CH5。
     *
     *   CH1  yaw 世界系位置      rad    IMU 换算后的基座世界 yaw（反馈）
     *   CH2  yaw 世界系角速度    rad/s
     *   CH3  yaw 参考位置        rad    限幅后的 gimbal_yaw_ref.position
     *   CH4  yaw 参考速度        rad/s
     *   CH5  cmd yaw 目标        rad    限幅前（cmd.yaw_x，世界系）
     *   CH6  cmd yaw 速度        rad/s
     *   CH7  yaw 关节角 θ        rad    wrap(原始 position − chassis_gimbal_offset)
     *   CH8  yaw 原始 position   rad    lib_motor 处理后的编码器值
     *   CH9  限幅窗口下界       rad    世界系；0 = 未启用限幅
     *   CH10 限幅窗口上界       rad    世界系；0 = 未启用限幅
     *   CH11 限幅生效           0/1
     *   CH12 gimbal_state       0~4    0失能 1立起中 2直立 3倒下中 4倒下
     *   CH13 yaw 力矩指令        Nm
     *   CH14 yaw 力矩实际下发    Nm
     *   CH15 底盘朝向估计        rad    过洞窗口用的底盘世界系朝向（不受力时更新）
     *   CH16 基座 pitch          rad    正 = 低头
     *   CH17 基座 roll           rad
     *   CH18 基座 pitch 角速度   rad/s
     *   CH19 pitchdown 关节位置  rad
     *   CH20 pitchdown 连杆世界角 rad   34.053°~73.731°（含基座 pitch）
     *   CH21 pitchup 世界 pitch  rad    末端连杆（低头为正）
     *   CH22 pitchup 关节坐标    rad
     *   CH23 pitchup 力矩指令    Nm
     *   CH24 pitchdown 力矩指令  Nm
     *   CH25 任务周期            ms */
    VofaSetChannel(1, gimbal_base_yaw);
    VofaSetChannel(2, gimbal_base_yaw_rate);
    VofaSetChannel(3, gimbal_yaw_ref.position);
    VofaSetChannel(4, gimbal_yaw_ref.speed);
    VofaSetChannel(5, gimbal_cmd2gimbal_data.yaw_x);
    VofaSetChannel(6, gimbal_cmd2gimbal_data.yaw_v);
    VofaSetChannel(7, gimbal_yaw_rel);
    VofaSetChannel(8, (float)yaw_ctrl.data.position);
    VofaSetChannel(9, gimbal_yaw_limit_min);
    VofaSetChannel(10, gimbal_yaw_limit_max);
    VofaSetChannel(11, gimbal_yaw_limit_active);
    VofaSetChannel(12, (float)gimbal_state);
    VofaSetChannel(13, yaw_motor_setref);
    VofaSetChannel(14, gimbal_yaw_out);
    VofaSetChannel(15, gimbal_yaw_chassis_est);
    VofaSetChannel(16, gimbal_base_pitch);
    VofaSetChannel(17, gimbal_base_roll);
    VofaSetChannel(18, gimbal_base_pitch_rate);
    VofaSetChannel(19, gimbal_pitchdown_pos);
    VofaSetChannel(20, gimbal_pitchdown_link_angle);
    VofaSetChannel(21, gimbal_pitchup_world_pitch);
    VofaSetChannel(22, gimbal_pitchup_pos);
    VofaSetChannel(23, pitchup_motor_setref);
    VofaSetChannel(24, pitchdown_motor_setref);
    VofaSetChannel(25, dt_s * 1000.0f);

    VofaSend();
#endif
}
