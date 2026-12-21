/**
 * @file app_gimbal.c
 * @brief 云台控制：三轴电机 + IMU 姿态 + 状态机 + cmd 指令
 *
 * 控制律结构参考 half_rudder_gimbal/app_gimbal（同一套状态机与三轴解算）。
 */

// app
#include "app_gimbal.h"
#include "app_cfg.h"
#include "app.h"
#include "app_cmd_gimbal.h" // gimbal2cmd / cmd2gimbal 队列句柄与数据结构
#include "app_parameter.h"  // 整定参数（电机 CAN/ID、双轴轴控、姿态过渡）
#include "robot_def.h"      // 机械常数（限位/零位/减速比/IMU 安装偏置）
// drv / drvlib
#include "drv_bmi088.h"
#include "drv_dmmotor.h"
#include "drv_vofa.h"                  // JustFloat 遥测（模块写通道，app 末尾统一 VofaSend）
#include "drvlib_bmi088_kalman_eskf.h" // BMI088 通信 + 预处理 + 四元数 ESKF（控制用）
#include "lib_axis_pid_lite.h"
#include "lib_axis_lqr_lite.h"
#include "gimbal_posture.h"
#include <math.h>
#include "lib_motor.h"
// lib
#include "lib_math.h"
// bsp
#include "bsp_sys_status.h"
#include "bsp_dwt.h"
// std
#include <stdbool.h>

/*============================================
 *              实例（3 电机 + 2 轴控 + 1 IMU）
 *============================================*/
/* 下 Pitch 只使用电机驱动与反馈处理，起落机构不创建轴控实例。 */
DRV_DMMOTOR_INSTANCE_DEF(pitchdown_motor); // 下 pitch：DM 电机驱动
LIB_MOTOR_INSTANCE_DEF(pitchdown_ctrl);    // 下 pitch：反馈后处理（多圈/方向/低通）

DRV_DMMOTOR_INSTANCE_DEF(pitchup_motor); // 上 pitch：DM 电机驱动
LIB_MOTOR_INSTANCE_DEF(pitchup_ctrl);    // 上 pitch：反馈后处理
static AxisPidLiteInstance pitchup_axis; // 上 pitch：轴控

DRV_DMMOTOR_INSTANCE_DEF(yaw_motor); // yaw：DM 电机驱动
LIB_MOTOR_INSTANCE_DEF(yaw_ctrl);    // yaw：反馈后处理
static AxisPidLiteInstance yaw_axis; // yaw：轴控

/* IMU：BMI088 通信实例（app 直接 Register/Config，ESKF 只读不碰硬件） */
BMI088_INSTANCE_DEF(bmi088_imu);

/* IMU：四元数 ESKF（控制用），与上面的 drv 实例共用同一颗 IMU 的样本 */
BMI088_KALMAN_ESKF_INSTANCE_DEF(bmi088_eskf);

/*============================================
 *              变量
 *============================================*/
/* PC 端标定结果（写死进固件；换 IMU / 拆装 / 改安装后必须重新标定并重烧）。
 * 整定参数（驱动/噪声/门限/VOFA 开关）在 app_parameter.h 的 IMU 段；
 * 本表是标定结果，留在 app_gimbal.c。
 * 用 lib/lib_imu_preproc/tools/bmi088_calib.py 从 ESKF 标定 VOFA（CH1~CH19）的 CSV 生成：
 *   app_parameter.h: GIMBAL_IMU_VOFA_ENABLE=1（ESKF 自己发 CH1~CH19 标定 VOFA），
 *   静止录 90~120s（要标温漂则录 30~60min 自热段、温差 >3℃），跑脚本后粘贴到下面。
 * 本次（2026-12-14）：data/1/vofa+.csv，静止 109s，温度 24.0~26.25℃，参考温度 25.38℃；
 * 温差只有 2.25℃，tempco 仍为 0，只标了陀螺零偏；要长期 yaw 精度需要补温漂。 */
static const LibImuCalib_s s_bmi088_calib_eskf = {
    .gyro =
        {
            .bias = {0.001806f, 0.002267f, -0.002425f},
            .bias_tempco = {0.0f, 0.0f, 0.0f},
        },
    .temp_ref = 25.38f,
};

/* cmd→gimbal：每拍取空（非阻塞），队列空时保留上一拍数据；gimbal→cmd 每拍回传 */
static cmd2gimbal_data_t gimbal_cmd2gimbal_data = {0};
static gimbal2cmd_data_t gimbal_app2cmd_data = {0};

/* ================= 重要中间量（每拍在 AppGimbalRun 更新，Live Watch 观察用）================= */
/* ---- 基座 3 轴姿态（ESKF 的基座系 ZYX 欧拉角）----
 *   gimbal_base_roll  ：横滚 (rad)
 *   gimbal_base_pitch ：俯仰 (rad)，**正 = 低头**
 *   gimbal_base_yaw   ：航向 (rad)，逆时针为正 */
static float gimbal_base_roll = 0.0f;
static float gimbal_base_pitch = 0.0f;
static float gimbal_base_yaw = 0.0f;
static float gimbal_base_pitch_rate = 0.0f; // 基座 pitch 角速度 (rad/s)
static float gimbal_base_yaw_rate = 0.0f;   // 基座 yaw 角速度 (rad/s)

/* ---- 关节量 ---- */
static float gimbal_pitchdown_pos = 0.0f; // 下 pitch 关节位置（编码器处理后，rad）
static float gimbal_pitchup_pos = 0.0f;   // 上 pitch 相对基座角 p（rad，向上为正，0 = 上 pitch 水平）
static float gimbal_yaw_rel = 0.0f;       // 云台相对底盘的 yaw 夹角（编码器，rad）
/* 云台基座 IMU 安全状态（cmd 联锁用）：正常 / 大角度异常；后续可扩展 */
static uint8_t gimbal_safety_state = GIMBAL_SAFETY_STATE_NORMAL;

/* ---- 末端连杆（炮管）世界系 pitch 与角速度 ----
 * 与 gimbal_base_pitch 同一约定：**正 = 低头**（绕基座 y 轴逆时针为正），0 = 世界水平 */
static float gimbal_pitchup_world_pitch = 0.0f;
static float gimbal_pitchup_world_pitch_vel = 0.0f;

/* ---- 状态机 / 三轴给定 ---- */
static gimbal_state_e gimbal_state = GIMBAL_STATE_DISABLE_e;
static AxisLiteRef_s gimbal_pitchup_ref;
static AxisLiteRef_s gimbal_yaw_ref;

/* 上次周期重发使能的时刻 (ms) */
static uint64_t gimbal_enable_last_ms = 0;
/* 可以有多个 FEEDBACK_CHECK，但只允许一个轴主动激励，避免同时运动且 VOFA 只记录其中一轴。 */
static_assert(GIMBAL_TEST_UP + GIMBAL_TEST_YAW <= 1, "Select one excitation axis; use FEEDBACK_CHECK for zero torque on the other axis");
static_assert(AXIS_LITE_STAGE_VALID(PITCHUP_AXIS_STAGE) && AXIS_LITE_STAGE_VALID(YAW_AXIS_STAGE), "Invalid axis stage");

/* 三轴力矩设定值 (Nm)：上 Pitch、Yaw 来自轴控，下 Pitch 由 app 合成。 */
static float pitchdown_motor_setref = 0.0f;
static float pitchup_motor_setref = 0.0f;
static float yaw_motor_setref = 0.0f;

static float gimbal_pitchup_ff = 0.0f; // 上 Pitch 重力前馈 (Nm)

/* 实际下发到 DM 的三轴力矩 (Nm；下 pitch 与 setref 相同，输出方向 NORMAL) */
static float gimbal_pitchdown_out = 0.0f;
static float gimbal_pitchup_out = 0.0f;
static float gimbal_yaw_out = 0.0f;

/* 上 Pitch 姿态过渡用的相对基座角 (rad) 与状态边沿检测 */
static float pitchup_posture_ref = 0.0f;
static gimbal_state_e gimbal_state_last = GIMBAL_STATE_DISABLE_e;

/* yaw 对正后锁存：一旦开始倒下就允许走完，不因中途 θ 抖动又停在半路 */
static GimbalPosture posture;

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
static void GimbalDMMotorSetMode(void *owner)
{
    DrvDMMotorSendCmd((DrvDMMotor_s *)owner, DRV_DM_CMD_MOTOR_MODE);
}

/* 三轴均须有新鲜且已使能的 DM 反馈。raw_speed_limit 是各轴原始电机速度上限 (rad/s)。 */
static bool MotorReady(const DrvDMMotorData_s *motor, uint64_t now_us, float raw_speed_limit)
{
    return motor->error == DRV_DM_STATE_ENABLED && motor->timestamp_us && now_us >= motor->timestamp_us &&
           now_us - motor->timestamp_us < GIMBAL_TEST_MAX_AGE_US && fabsf(motor->speed) < raw_speed_limit && isfinite(motor->position) &&
           isfinite(motor->torque);
}

/* Yaw 实验要求下 Pitch 到顶；上 Pitch 实验检查编码器关节行程。 */
static bool TestGeometryValid(void)
{
    if (GIMBAL_TEST_YAW)
        return gimbal_pitchdown_pos >= pitchdown_position_max - GIMBAL_POSTURE_STAND_EPS;
    return gimbal_pitchup_pos > PITCH_POS_LIMIT_MIN + PITCHUP_TEST_MARGIN && gimbal_pitchup_pos < PITCH_POS_LIMIT_MAX - PITCHUP_TEST_MARGIN;
}

/* 仅在 GIMBAL_EXCITATION_AXIS 非零时调用。观测轴另由 GIMBAL_LOG_AXIS 决定。 */
static AxisPidLiteInstance *TestAxis(void)
{
    return GIMBAL_TEST_UP ? &pitchup_axis : &yaw_axis;
}

/* 上 Pitch、Yaw 先按 PID 初始化。15～17 可把被测轴的反馈回调换成 LQR/LQI，不另建轨迹或力矩输出路径。
 * 回调持有 lqr 指针，实例必须比初始化函数活得久；design_dt 要和离线设计 K 的周期一致。 */
static bool InitTestController(void)
{
    const bool use_lqr = GIMBAL_TEST_UP ? PITCHUP_TEST_USE_LQR : YAW_TEST_USE_LQR;
    if (!GIMBAL_EXCITATION_AXIS || !use_lqr)
        return true;
    AxisPidLiteInstance *selected = TestAxis();
    const AxisLiteStage_e stage = selected->stages.stage;
    static AxisLqrLiteInstance lqr;
    AxisLqrLiteConfig_s config = GIMBAL_TEST_UP ? (AxisLqrLiteConfig_s)PITCHUP_TEST_LQR : (AxisLqrLiteConfig_s)YAW_TEST_LQR;
    config.wrap_range = selected->stages.wrap_range;
    return stage >= AXIS_LITE_STAGE_POSITION_TUNE && config.gain[0] > 0.0f && config.gain[1] > 0.0f && AxisLqrLiteBind(&lqr, &config, &selected->axis);
}

#if VOFA_GIMBAL_AXIS
/* I0 由 VOFA 驱动写时间戳。I1～3 是当前反馈，即使失能也会更新；I4～14 是本拍控制量。
 * 实验 I19 用 24 位整数存入 float：[23:20]=0xB，[19:18]轴号，[17:13]Stage 编号，
 * [12:10]实验状态(0 空闲/1 等待/2 运行/3 完成/4 中止/5 触限仅重力)，[9:7]机构姿态，[6:5]安全状态，
 * [4:3]控制模式，[2]饱和，[1]控制样本有效，[0]DM 协议使能。全 NORMAL 仍用旧 0xA1 格式。 */
static void RecordAxis(const AxisPidLiteInstance *inst, const AxisLiteState_s *state, const DrvDMMotorData_s *raw)
{
    static uint32_t sequence;
    const AxisLiteSample_s *sample = &inst->axis.sample;
    const uint64_t now = DWT_GetTimeUs();
    const float age = raw->timestamp_us && now >= raw->timestamp_us ? (float)(now - raw->timestamp_us) : -1.0f;
    uint32_t flags = 0xB00000u | ((uint32_t)GIMBAL_LOG_AXIS << 18) | ((uint32_t)inst->stages.stage << 13) |
                     ((uint32_t)inst->stages.runtime.experiment.status << 10) | ((uint32_t)gimbal_state << 7) | ((uint32_t)gimbal_safety_state << 5) |
                     ((uint32_t)sample->mode << 3) | ((uint32_t)sample->saturated << 2) | ((uint32_t)sample->valid << 1) | (raw->error == DRV_DM_STATE_ENABLED);
    if (!GIMBAL_TEST_ACTIVE)
        flags = 0xA10000u | ((uint32_t)VOFA_GIMBAL_AXIS << 12) | ((uint32_t)gimbal_state << 8) | ((uint32_t)gimbal_safety_state << 4) |
                ((uint32_t)sample->mode << 2) | ((uint32_t)sample->saturated << 1) | (uint32_t)sample->valid;
    /* I1～3 世界角/速度/反馈力矩；I4～6 参考位置/速度/加速度；I7～9 重力/惯量/摩擦。
     * I10～11 实验为反馈力矩/档号，正常为位置环/速度环输出。I12～14 请求/限幅后命令/激励。
     * I13 尚未乘电机方向，不是实测力矩。I15～19 原始角/原始速度/CAN 年龄(μs)/帧序号/状态字。 */
    const float channels[] = {state->position,
                              state->speed,
                              state->torque,
                              sample->ref.position,
                              sample->ref.speed,
                              sample->ref.acceleration,
                              inst->params.gravity_ff,
                              inst->params.inertia_ff,
                              inst->params.friction_ff,
                              GIMBAL_TEST_ACTIVE ? sample->feedback : inst->pos_pid.output,
                              GIMBAL_TEST_ACTIVE ? (float)inst->stages.runtime.level : inst->vel_pid.output,
                              sample->requested,
                              sample->applied,
                              sample->injection,
                              raw->position,
                              raw->speed,
                              age,
                              (float)sequence,
                              (float)flags};
    static_assert(sizeof(channels) / sizeof(channels[0]) == VOFA_CHANNELS);
    for (uint8_t index = 0; index < VOFA_CHANNELS; ++index)
        VofaSetChannel((uint8_t)(index + 1u), channels[index]);
    sequence = (sequence + 1u) & 0xffffffu;
}
#endif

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
     * 力矩由轴控或机构逻辑算出，控制核只负责多圈累加、方向和速度低通。
     *   pitchdown：单圈绝对位置 + 偏置到"倒下端 = 0"，WRAP 折回（行程 < π，
     *              切点落在机械行程外），与开机姿态 / 是否跨过 ±π 无关
     *   pitchup  ：连续位置（原始读数 1.18~2.74，不跨 ±π）
     *   yaw      ：WRAP ±π、span = 0（单圈绝对位置，不做多圈累加，避免累计误差） */
    LibMotor_Config_s pitchdown_ctrl_cfg = {
        .loop_type = LIB_MOTOR_LOOP_OPEN,
        /* 输出方向 NORMAL：正力矩 = 关节位置增大（倒下→直立方向）。 */
        .motor_direction = LIB_MOTOR_DIRECTION_NORMAL,    // 输出方向
        .feedback_direction = LIB_MOTOR_DIRECTION_NORMAL, // 反馈方向
        /* 下 pitch 跨 ±π：坐标 = wrap(raw - 倒下端点读数 pitchdown_encoder_lye)，
         * 0 = 倒下、max = 立起（行程由标定的两个端点读数自动推出）。
         * 行程 < π，WRAP 的切点 ±π 落在机械行程之外，行程内不会跳变；
         * 多圈计数照算，但整圈会被 WRAP 折掉，所以与开机时停在哪一端无关。 */
        .position_mode = LIB_MOTOR_POS_WRAP,
        .angle_limit_min = -GIMBAL_DM_POS_MAX,
        .angle_limit_max = GIMBAL_DM_POS_MAX,
        .position_span = 2.0f * GIMBAL_DM_POS_MAX,
        .position_offset = -pitchdown_encoder_lye,
        .lpf_enable = LIB_MOTOR_LPF_ENABLE,
        .lpf_rc = PITCHDOWN_CTRL_LPF_RC,
        .current_lpf_rc = 0.0f,
        .speed_ma_enable = PITCHDOWN_CTRL_SPEED_MA_ENABLE,
        .dt_max = GIMBAL_CTRL_DT_MAX_S,
        .vofa_enable = 0,
    };

    /* ⚠ 不能直接继承下 pitch 的 WRAP/偏置：上 pitch 的原始读数 1.18~2.74 不跨 ±π，
     * 仍用连续位置、offset = 0，否则 gimbal_pitchup_pos 会整体错位。 */
    LibMotor_Config_s pitchup_ctrl_cfg = pitchdown_ctrl_cfg;
    /* 判向只改输出符号，避免同时翻转位置/速度反馈，破坏已标定的上、下 Pitch 角度关系。 */
    pitchup_ctrl_cfg.motor_direction = PITCHUP_TORQUE_DIRECTION;
    pitchup_ctrl_cfg.lpf_rc = PITCHUP_CTRL_LPF_RC;
    pitchup_ctrl_cfg.speed_ma_enable = PITCHUP_CTRL_SPEED_MA_ENABLE;
    pitchup_ctrl_cfg.position_mode = LIB_MOTOR_POS_CONTINUOUS;
    pitchup_ctrl_cfg.position_offset = 0.0f;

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
        .lpf_rc = YAW_CTRL_LPF_RC,
        .current_lpf_rc = 0.0f,
        .speed_ma_enable = YAW_CTRL_SPEED_MA_ENABLE,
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
    GimbalDMMotorSetMode(&pitchdown_motor);
    GimbalDMMotorSetMode(&pitchup_motor);
    GimbalDMMotorSetMode(&yaw_motor);

    Daemon_Config_s pitchdown_daemon_cfg = {
        .reload_count = GIMBAL_DM_DAEMON_RELOAD_MS,
        .fault_action = DAEMON_FAULT_NONE,
        .callback = GimbalDMMotorSetMode,
        .owner_id = &pitchdown_motor,
    };
    Daemon_Config_s pitchup_daemon_cfg = {
        .reload_count = GIMBAL_DM_DAEMON_RELOAD_MS,
        .fault_action = DAEMON_FAULT_NONE,
        .callback = GimbalDMMotorSetMode,
        .owner_id = &pitchup_motor,
    };
    Daemon_Config_s yaw_daemon_cfg = {
        .reload_count = GIMBAL_DM_DAEMON_RELOAD_MS,
        .fault_action = DAEMON_FAULT_NONE,
        .callback = GimbalDMMotorSetMode,
        .owner_id = &yaw_motor,
    };
    DaemonConfig(pitchdown_motor.daemon, &pitchdown_daemon_cfg);
    DaemonConfig(pitchup_motor.daemon, &pitchup_daemon_cfg);
    DaemonConfig(yaw_motor.daemon, &yaw_daemon_cfg);

    /* ---- 4. 上 Pitch 和 Yaw 轴控（axis_pid_lite）----
     * stage 选任务，experiment 设激励和保护，bootstrap 是辨识期临时增益，params 是各轴模型。
     * 重力模型角 = state.position = 世界系连杆角，所以前馈里不用再补基座姿态。 */
    static const AxisPidLite_Init_Config_s pitchup_axis_cfg = {
        .stage = PITCHUP_AXIS_STAGE,
        .notch = PITCHUP_NOTCH,
        .bootstrap = PITCHUP_TEST_BASE_PID,
        .delay_ms = PITCHUP_AXIS_DELAY_MS,
        .experiment = PITCHUP_TEST_CONFIG,
        .params =
            {
                .gear_ratio = PITCHUP_AXIS_GEAR_RATIO,
                .gravity = PITCHUP_AXIS_GRAVITY,
                .gravity_offset = PITCHUP_GRAVITY_OFFSET,
                .torque_bias = PITCHUP_GRAVITY_BIAS,
                PITCHUP_AXIS_FRICTION,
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

    static const AxisPidLite_Init_Config_s yaw_axis_cfg = {
        .stage = YAW_AXIS_STAGE,
        .notch = YAW_NOTCH,
        .bootstrap = YAW_TEST_BASE_PID,
        .delay_ms = YAW_AXIS_DELAY_MS,
        .experiment = YAW_TEST_CONFIG,
        .params =
            {
                .gear_ratio = YAW_AXIS_GEAR_RATIO,
                .gravity = YAW_AXIS_GRAVITY,
                .gravity_offset = YAW_GRAVITY_OFFSET,
                .torque_bias = YAW_GRAVITY_BIAS,
                YAW_AXIS_FRICTION,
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
    if (!InitTestController())
    {
        /* 绑定失败时让被测轴的 Step 拒绝输出，不能悄悄换回 PID 做实验。 */
        TestAxis()->axis.params = NULL;
        BSP_ASSERT_APP();
    }

    // ---- 4.5 IMU：BMI088 通信（app 直接 Register/Config，ESKF 只读不碰硬件）----
    BSP_ASSERT_APP_CALL(BMI088Register(&bmi088_imu));
    BMI088_Config_s bmi088_imu_cfg = {
        .spi_e = GIMBAL_BMI088_SPI,
        .cs_acc_e = GIMBAL_BMI088_CS_ACC,
        .cs_gyro_e = GIMBAL_BMI088_CS_GYRO,
        .int_acc_e = GIMBAL_BMI088_INT_ACC,
        .int_gyro_e = GIMBAL_BMI088_INT_GYRO,
        .daemon_reload = GIMBAL_BMI088_DAEMON_RELOAD,
        .daemon_fault = GIMBAL_BMI088_DAEMON_FAULT,
        .acc_range = GIMBAL_BMI088_ACC_RANGE,
        .acc_bwp = GIMBAL_BMI088_ACC_BWP,
        .acc_odr = GIMBAL_BMI088_ACC_ODR,
        .gyro_range = GIMBAL_BMI088_GYRO_RANGE,
        .gyro_conf = GIMBAL_BMI088_GYRO_CONF,
        .work_mode = GIMBAL_BMI088_WORK_MODE,
        .spi_mode = GIMBAL_BMI088_SPI_MODE,
        .spi_timeout_ms = GIMBAL_BMI088_SPI_TIMEOUT_MS,
    };
    BSP_ASSERT_APP_CALL(BMI088Config(&bmi088_imu, &bmi088_imu_cfg));

    /* ---- 5.5 ESKF 姿态（控制用）----
     * ESKF 把标定/安装矩阵/姿态一体；bias 冻结 + |ω| 门限是上一轮定位出来的两条
     * 防护，想复现"零偏被带跑"就把 bias_est_disable 改回 0。参数都在
     * app_parameter.h 的 IMU 段。 */
    BMI088KalmanEskf_Config_s eskf_cfg = {
        .imu = &bmi088_imu,
        .preproc =
            {
                .calib = &s_bmi088_calib_eskf,
                .mount =
                    {
                        .pos = {.x = GIMBAL_IMU_POS_X, .y = GIMBAL_IMU_POS_Y, .z = GIMBAL_IMU_POS_Z},
                        .x_axis = GIMBAL_IMU_AXIS_X,
                        .y_axis = GIMBAL_IMU_AXIS_Y,
                        .z_axis = GIMBAL_IMU_AXIS_Z,
                    },
                .temp_lpf_alpha = GIMBAL_IMU_TEMP_LPF_ALPHA,
                .dt_max = GIMBAL_IMU_DT_MAX,
                .gyro_gate = GIMBAL_IMU_GYRO_GATE,
            },
        .q_att = GIMBAL_IMU_Q_ATT,
        .q_bg = GIMBAL_IMU_Q_BG,
        .r_acc = GIMBAL_IMU_R_ACC,
        .p0_att = GIMBAL_IMU_P0_ATT,
        .p0_bg = GIMBAL_IMU_P0_BG,
        .bias_est_disable = GIMBAL_IMU_BIAS_EST_DISABLE,
        /* 1 = ESKF 写 CH1~CH19 标定数据（不自己发帧；app 末尾统一 VofaSend）；0 = 不写。 */
        .vofa_enable = GIMBAL_IMU_VOFA_ENABLE,
    };
    BSP_ASSERT_APP_CALL(BMI088KalmanEskfConfig(&bmi088_eskf, &eskf_cfg));

    // ---- 6. 云台状态机：上电先「失能」，等 cmd 第一帧模式再换档 ----
    GimbalPostureInit(&posture);
}

void AppGimbalRun(float dt, uint64_t time_stamp)
{
    const float dt_s = dt * 0.001f; // APP_TASK_DEF 的 dt 是 ms，控制核/轴控要秒

    /* 周期重发使能（老代码同一策略）：只发一次时，电机晚于 STM 上电会永远收不到 MIT 命令。
     * 无条件按固定周期重发，不依赖 daemon 在线状态；与离线回调的重发并存，最多多发几帧。 */
    if ((time_stamp - gimbal_enable_last_ms) >= (uint64_t)GIMBAL_ENABLE_RESEND_MS)
    {
        gimbal_enable_last_ms = time_stamp;
        GimbalDMMotorSetMode(&pitchdown_motor);
        GimbalDMMotorSetMode(&pitchup_motor);
        GimbalDMMotorSetMode(&yaw_motor);
    }

    // ---- 1. 接收 cmd 消息（队列每拍取空，非阻塞；队列空时保留上一拍数据）----
    xQueueReceive(cmd2gimbal_queue_handle, &gimbal_cmd2gimbal_data, 0);
    time_stamp = DWT_GetTimeUs() / 1000u;
    if (!GimbalCommandValid(&gimbal_cmd2gimbal_data, time_stamp))
        gimbal_cmd2gimbal_data = (cmd2gimbal_data_t){0};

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
    /* 下 pitch 已是"相对倒下端的行程"（lib_motor 已用 WRAP + offset 平移、折回）：
     * 0 = 倒下、pitchdown_position_max = 立起，见 robot_def.h / lib_motor 配置。 */
    gimbal_pitchdown_pos = (float)pitchdown_ctrl.data.position;
    /* 上 pitch 相对基座角 p（向上为正，0 = 上 pitch 水平）：
     *   p = (u - U2) - (d - Dmin) + (Dmax - Dmin)
     * 上 pitch 编码器读数里带着下 pitch 的转角，减去 (d - Dmin) 后只剩上 pitch 相对基座角；
     * 再补上下 pitch 行程，把零点放到"下 pitch 直立、上 pitch 水平"（U2）。
     * “下 pitch 倒下、上 pitch 水平”的读数 U0 已由 U2 − 行程推出，不再单独标定。 */
    gimbal_pitchup_pos = (float)((pitchup_ctrl.data.position - (double)pitchup_position_2) - (pitchdown_ctrl.data.position - (double)pitchdown_position_min) +
                                 (double)(pitchdown_position_max - pitchdown_position_min));

    /* yaw 相对底盘前进方向的夹角 θ（编码器关节角，不是世界系航向）：
     * ① 倒下许可直接用它判断是否在下面这组 yaw 限位内；② 底盘跟随的目标偏角也用它；
     * ③ 过洞窗口以它为零位基准。
     * 机械零位：chassis_gimbal_offset = 过洞左右最远读数的中点（robot_def.h）。 */
    gimbal_yaw_rel = Lib_Math_WrapAngleNegPIToPI((float)yaw_ctrl.data.position - chassis_gimbal_offset);
    // ---- 4. IMU 姿态：ESKF（标定/安装矩阵/姿态在模块内；drv 通信实例由 app 持有）----
    BMI088KalmanEskfUpdate(&bmi088_eskf);
    const BMI088KalmanEskf_Data_t eskf_data = BMI088KalmanEskfGetData(&bmi088_eskf);

    gimbal_base_roll = eskf_data.euler.roll;
    gimbal_base_pitch = eskf_data.euler.pitch;
    gimbal_base_yaw = eskf_data.euler.yaw;

    /* 注意坐标系：ESKF 预处理已用 GIMBAL_IMU_AXIS_* 把 IMU 转到云台基座系，
     * 这里的 gimbal_base_roll/pitch 就是基座系角度（不是 sensor 原始轴），不能再乘一次安装矩阵。
     * 基座系 pitch/roll 大角度判据：sqrt(pitch² + roll²) > 宏；IMU 无效也按异常。 */
    const float gimbal_base_tilt = Lib_Math_Sqrt(gimbal_base_pitch * gimbal_base_pitch + gimbal_base_roll * gimbal_base_roll);
    gimbal_safety_state =
        ((eskf_data.valid == 0u) || !isfinite(gimbal_base_tilt) || (gimbal_base_tilt > IMU_TILT_ABNORMAL_RAD)) ? GIMBAL_SAFETY_STATE_LARGE_ANGLE_ABNORMAL : GIMBAL_SAFETY_STATE_NORMAL;

    /* 基座欧拉角速率（gyro 已在预处理里换到基座系）：
     *   θ̇ = cosφ·ωy − sinφ·ωz，ψ̇ = (sinφ·ωy + cosφ·ωz)/cosθ
     * 用 gyro − bg（当前 bias_est_disable=1，bg 恒 0；以后打开零偏估计也正确）。 */
    float sr_b, cr_b;
    Lib_Math_SinCos(gimbal_base_roll, &sr_b, &cr_b);
    const float cp_b = Lib_Math_Cos(gimbal_base_pitch);
    const float gy_b = eskf_data.gyro[1] - eskf_data.bg[1];
    const float gz_b = eskf_data.gyro[2] - eskf_data.bg[2];
    gimbal_base_pitch_rate = cr_b * gy_b - sr_b * gz_b;
    gimbal_base_yaw_rate = (cp_b > 0.1f) ? ((sr_b * gy_b + cr_b * gz_b) / cp_b) : 0.0f;

    /* pitchup 末端连杆的世界系 pitch（与 gimbal_base_pitch 同向：**正 = 低头**，0 = 世界水平）：
     *   p = gimbal_pitchup_pos   （末端相对基座角，向上为正）
     *   gimbal_pitchup_world_pitch     = gimbal_base_pitch − p
     *   gimbal_pitchup_world_pitch_vel = gimbal_base_pitch_rate − ṗ，ṗ = 上电机速度 − 下电机速度 */
    gimbal_pitchup_world_pitch = gimbal_base_pitch - gimbal_pitchup_pos;
    gimbal_pitchup_world_pitch_vel = gimbal_base_pitch_rate - (float)(pitchup_ctrl.data.speed - pitchdown_ctrl.data.speed);

    /* 回传 cmd 仍用 cmd 的约定（pitch_x 向上为正、0 = 世界水平），故取反 */
    const float pitch_up_cmd = -gimbal_pitchup_world_pitch;
    const float pitch_vel_up_cmd = -gimbal_pitchup_world_pitch_vel;

    /* ---- 5. 轴控反馈输入 ----
     * pitch 用 lib_motor 处理后的关节量；yaw 用**基座**世界系量（编码器给的是相对底盘角，
     * 底盘自转/被推动时不是真实指向，控世界系航向必须用世界系反馈）。 */
    /* 两轴都用**世界系位置**：重力前馈的 cos 和闭环位置反馈都是它（含基座姿态/串联补偿） */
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
    if (!pitchdown_fb.timestamp_us || !pitchup_fb.timestamp_us || !yaw_fb.timestamp_us || !DaemonIsOnline(pitchdown_motor.daemon) ||
        !DaemonIsOnline(pitchup_motor.daemon) || !DaemonIsOnline(yaw_motor.daemon) || !isfinite(pitchup_state.position) || !isfinite(pitchup_state.speed) ||
        !isfinite(gimbal_pitchdown_pos) || !isfinite(pitchdown_ctrl.data.speed) || !isfinite(yaw_state.position) || !isfinite(yaw_state.speed) ||
        !isfinite(gimbal_yaw_rel) || !isfinite(yaw_ctrl.data.speed))
        gimbal_safety_state = GIMBAL_SAFETY_STATE_FEEDBACK_INVALID;
    if (GIMBAL_TEST_ACTIVE)
    {
        const uint64_t now_us = DWT_GetTimeUs();
        if (!MotorReady(&pitchup_data, now_us, PITCHUP_TEST_RAW_SPEED_LIMIT) || !MotorReady(&yaw_data, now_us, YAW_TEST_RAW_SPEED_LIMIT) ||
            !MotorReady(&pitchdown_data, now_us, PITCHDOWN_RAW_SPEED_LIMIT))
            gimbal_safety_state = GIMBAL_SAFETY_STATE_FEEDBACK_INVALID;
    }
    if (gimbal_safety_state != GIMBAL_SAFETY_STATE_NORMAL)
        gimbal_cmd2gimbal_data = (cmd2gimbal_data_t){0};
    gimbal_state = GimbalPostureUpdate(&posture, gimbal_cmd2gimbal_data.mode, gimbal_pitchdown_pos, gimbal_yaw_rel);

    /* 这里只决定是否运行轴控，不控制 DM 协议使能。是否闭环取决于各轴 Stage。 */
    const uint8_t pitch_on = (GIMBAL_STATE_DISABLE_e != gimbal_state) ? 1u : 0u;
    const uint8_t yaw_on = (GIMBAL_STATE_DISABLE_e != gimbal_state) ? 1u : 0u;

    /* 状态切换时把姿态设定值锚在当前实测位置，避免 target 从旧状态残留值跳变 */
    if (gimbal_state != gimbal_state_last)
    {
        if (gimbal_state == GIMBAL_STATE_DISABLE_e)
        {
            /* 失能边沿清 PID、陷波和计时；再次使能时除 01、02 外立即补重力，定时实验重新等待。 */
            AxisPidLiteResetFeedback(&pitchup_axis);
            AxisPidLiteResetFeedback(&yaw_axis);
        }
        pitchup_posture_ref = gimbal_pitchup_pos;
        gimbal_state_last = gimbal_state;
    }

    pitchup_motor_setref = 0.0f;
    pitchdown_motor_setref = GimbalPitchdownTorque(gimbal_state, posture.fall_permitted, gimbal_pitchdown_pos, pitchdown_ctrl.data.speed,
                                                  gimbal_base_pitch, gimbal_base_pitch_rate);
    yaw_motor_setref = 0.0f;

    // ---- 7. 上 Pitch 和 Yaw 给定 ----
    /* 调试：01 给零，02 仅发脉冲；其余阶段使能即补重力，混用时 NORMAL 收到 NULL 只补重力。
     * 上 Pitch 触限只停运动，不撤重力；Yaw 不满足直立条件仍中止。 */
    if (GIMBAL_TEST_ACTIVE && pitch_on)
    {
        if (GIMBAL_TEST_UP && !TestGeometryValid())
            AxisStageLimitMotion(&pitchup_axis.stages, &pitchup_axis.axis);
        else if (GIMBAL_TEST_YAW && !TestGeometryValid())
            AxisStageAbort(&yaw_axis.stages, &yaw_axis.axis);
        pitchup_motor_setref = AxisPidLiteStep(&pitchup_axis, &pitchup_state, NULL, dt_s);
        yaw_motor_setref = AxisPidLiteStep(&yaw_axis, &yaw_state, NULL, dt_s);
    }
    else if (pitch_on)
    {
        const float slew_max = GIMBAL_POSTURE_SLEW_RATE * dt_s;
        float pitchup_step = 0.0f;
        uint8_t pitchup_use_cmd = 0;

        switch (gimbal_state)
        {
        case GIMBAL_STATE_RISING_e:
        case GIMBAL_STATE_STAND_e:
            pitchup_use_cmd = 1;
            break;

        case GIMBAL_STATE_FALLING_e:
            if (posture.fall_permitted)
            {
                pitchup_step = GimbalSlewStep(&pitchup_posture_ref, 0.0f, slew_max);
            }
            break; // 未对正：ref 保持进入 falling 时的位置

        case GIMBAL_STATE_LYING_e:
            pitchup_step = GimbalSlewStep(&pitchup_posture_ref, 0.0f, slew_max);
            break;

        case GIMBAL_STATE_DISABLE_e:
        default:
            break;
        }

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
            // 姿态过渡/倒下保持：pitchup_posture_ref 就是 p（向上为正，0 = 上 pitch 水平），
            // 换世界系 world = p − base_pitch；速度同样扣基座 pitch 速率
            gimbal_pitchup_ref.position = pitchup_posture_ref - gimbal_base_pitch;
            gimbal_pitchup_ref.speed = ((dt_s > 0.0f) ? (pitchup_step / dt_s) : 0.0f) - gimbal_base_pitch_rate;
            gimbal_pitchup_ref.acceleration = 0.0f;
        }
        /* 重力前馈由轴控算：模型角就是 state.position = 末端连杆世界系 pitch */
        pitchup_motor_setref = AxisPidLiteStep(&pitchup_axis, &pitchup_state, &gimbal_pitchup_ref, dt_s);
    }

    // setref-yaw：外部设定值来自 cmd（世界系 yaw；过洞限位已在 cmd 用 IMU + yaw 编码器夹好）
    if (!GIMBAL_TEST_ACTIVE && yaw_on)
    {
        gimbal_yaw_ref = (AxisLiteRef_s){
            .position = gimbal_cmd2gimbal_data.yaw_x,
            .speed = gimbal_cmd2gimbal_data.yaw_v,
            .acceleration = gimbal_cmd2gimbal_data.yaw_a,
        };
        yaw_motor_setref = AxisPidLiteStep(&yaw_axis, &yaw_state, &gimbal_yaw_ref, dt_s);
    }

    // ---- 8. 下发：经 lib_motor 方向修正后写 DM 电机 ----
    /* 下 Pitch 已在机构控制中限幅；上 Pitch、Yaw 由轴控处理限幅和抗饱和。 */
    const float pitchup_limit = fminf(GIMBAL_PITCHUP_TORQUE_MAX, GIMBAL_DM_T_RANGE);
    const float yaw_limit = fminf(GIMBAL_YAW_TORQUE_MAX, GIMBAL_DM_T_RANGE);
    pitchup_motor_setref = AxisPidLiteLimitTorque(&pitchup_axis, pitchup_motor_setref, pitchup_limit, PITCHUP_VEL_KAW);
    gimbal_pitchup_ff = pitchup_axis.params.gravity_ff;
    yaw_motor_setref = AxisPidLiteLimitTorque(&yaw_axis, yaw_motor_setref, yaw_limit, YAW_VEL_KAW);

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
     *   yaw_motor_position / _vel  ：yaw 编码器关节角（底盘侧用 `− chassis_gimbal_offset` 算 θ）
     *   pitch_down_position        ：下 pitch 相对倒下端的行程 (rad，0 = 倒下)
     *   safety_state               ：基座 IMU 安全状态（cmd 大角度联锁用） */
    gimbal_app2cmd_data.timestamp_ms = time_stamp;
    gimbal_app2cmd_data.state = gimbal_state;
    gimbal_app2cmd_data.pitch_position = pitch_up_cmd;
    gimbal_app2cmd_data.pitch_vel = pitch_vel_up_cmd;
    gimbal_app2cmd_data.yaw_position = gimbal_base_yaw;
    gimbal_app2cmd_data.yaw_vel = gimbal_base_yaw_rate;
    gimbal_app2cmd_data.pitch_down_position = gimbal_pitchdown_pos;
    gimbal_app2cmd_data.yaw_motor_position = (float)yaw_ctrl.data.position;
    gimbal_app2cmd_data.yaw_motor_vel = yaw_ctrl.data.speed;
    gimbal_app2cmd_data.safety_state = gimbal_safety_state;
    xQueueOverwrite(gimbal2cmd_queue_handle, &gimbal_app2cmd_data);

    /* ---- 10. VOFA：各模块只写通道，这里统一发帧 ---- */
#if VOFA_GIMBAL_AXIS
    if (GIMBAL_LOG_AXIS == 1)
        RecordAxis(&pitchup_axis, &pitchup_state, &pitchup_data);
    else
        RecordAxis(&yaw_axis, &yaw_state, &yaw_data);
#endif
#if (VOFA_GIMBAL_AXIS != 0) || GIMBAL_IMU_VOFA_ENABLE
    VofaSend();
#endif
}
