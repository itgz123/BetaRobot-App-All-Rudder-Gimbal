#include "app_shoot.h"
#include "app_cfg.h"
#include "app.h"
#include "lib_fault.h"
#include "shoot_gate.h"
#include "app_cmd_shoot.h"
#include "app_parameter.h"
#include "bsp_dwt.h"
#include "bsp_sys_status.h"
#include "drv_djimotor_broadcast.h"
#include "lib_motor.h"
#include "lib_traj_jerk.h"
#include <math.h>
#include <stdbool.h>

DRV_DJIMOTOR_BROADCAST_INSTANCE_DEF(friction_motor);
DRV_DJIMOTOR_BROADCAST_INSTANCE_DEF(trigger_motor);
DRV_DJIMOTOR_BROADCAST_GROUP_DEF(friction_group);
DRV_DJIMOTOR_BROADCAST_GROUP_DEF(trigger_group);
LIB_MOTOR_INSTANCE_DEF(friction_ctrl);
LIB_MOTOR_INSTANCE_DEF(trigger_ctrl);
LIB_TRAJ_INSTANCE_DEF(trigger_traj);

typedef enum : uint8_t
{
    TRIGGER_IDLE,
    TRIGGER_INDEX,
    TRIGGER_AUTO,
    TRIGGER_SETTLING,
} trigger_state_e;

typedef struct
{
    trigger_state_e state;
    uint8_t visual_control;
    float fire_rate;
    float grid_origin;
    int32_t target_slot;
    float plan_start;
    float position;
    float velocity;
    float friction_ff;
    bool stuck;
} trigger_motion_t;

static trigger_motion_t trigger;
static ShootGate trigger_gate;
#if VOFA_SHOOT_DIAG
static bool trigger_start_requested;
static bool plan_failed;
#endif
static LibFaultInstance_s jam;
static float friction_ref;
static cmd2shoot_data_t command;

static void motor_init(DrvDJIMotorBroadcast_s *motor, DrvDJIMotorBroadcastGroup_s *group, BoardCAN_e bus, uint8_t motor_id)
{
    const DrvDJIMotorBroadcastConfig_s config = {
        .group = group,
        .can_e = bus,
        .model = DRV_DJI_MODEL_M3508,
        .motor_id = motor_id,
        .torque_constant = 1.0f,
        .reload_count = SHOOT_MOTOR_TIMEOUT_MS,
        .fault_action = DAEMON_FAULT_NONE,
        .timeout_ms = 1,
    };
    BSP_ASSERT_APP_CALL(DrvDJIMotorBroadcastRegister(motor));
    BSP_ASSERT_APP_CALL(DrvDJIMotorBroadcastConfig(motor, &config));
}

void AppShootInit(void)
{
    const LibFaultConfig_s jam_config = {.recovery = LIB_FAULT_AUTO, .assert_delay_us = (uint64_t)(TRIGGER_STUCK_CUT_HOLD_MS * 1000.0f)};
    if (!LibFaultInit(&jam, &jam_config) || !ShootGateInit(&trigger_gate))
        BSP_ASSERT_APP();
    motor_init(&friction_motor, &friction_group, FRICTION_MOTOR_CAN, FRICTION_MOTOR_ID);
    motor_init(&trigger_motor, TRIGGER_MOTOR_CAN == FRICTION_MOTOR_CAN ? &friction_group : &trigger_group, TRIGGER_MOTOR_CAN, TRIGGER_MOTOR_ID);

    const uint32_t pid_limits = PID_ENABLE_TRAPEZOID_INTEGRAL | PID_ENABLE_OUTPUT_LIMIT | PID_ENABLE_INTEGRAL_LIMIT;
    LibMotor_Config_s config = {
        .loop_type = LIB_MOTOR_LOOP_SPEED,
        .motor_direction = LIB_MOTOR_DIRECTION_REVERSE,
        .feedback_direction = LIB_MOTOR_DIRECTION_REVERSE,
        .position_mode = LIB_MOTOR_POS_CONTINUOUS,
        .position_span = M_2PI,
        .lpf_enable = LIB_MOTOR_LPF_ENABLE,
        .lpf_rc = FRICTION_SPEED_LPF_RC,
        .dt_max = 0.01f,
        .pid[LIB_MOTOR_STAGE_SPEED] =
            {
                .kp = FRICTION_SPEED_KP,
                .ki = FRICTION_SPEED_KI,
                .integral_limit = FRICTION_I_LIMIT,
                .coef_a = FRICTION_VARINT_A,
                .coef_b = FRICTION_VARINT_B,
                .out_max = FRICTION_I_MAX,
                .out_min = -FRICTION_I_MAX,
                .config_mask = pid_limits | PID_ENABLE_CHANGING_INTEGRATION,
            },
    };
    BSP_ASSERT_APP_CALL(LibMotorRegister(&friction_ctrl));
    BSP_ASSERT_APP_CALL(LibMotorConfig(&friction_ctrl, &config));

    config.loop_type = LIB_MOTOR_LOOP_ANGLE | LIB_MOTOR_LOOP_SPEED;
    config.lpf_rc = TRIGGER_SPEED_LPF_RC;
    config.angle_feedforward_src = LIB_MOTOR_FF_EXTERNAL;
    config.angle_feedforward_ptr = &trigger.velocity;
    config.speed_feedforward_src = LIB_MOTOR_FF_EXTERNAL;
    config.speed_feedforward_ptr = &trigger.friction_ff;
    config.pid[LIB_MOTOR_STAGE_ANGLE] = (PID_Init_Config_s){
        .kp = TRIGGER_ANGLE_KP,
        .out_max = TRIGGER_ANGLE_VMAX,
        .out_min = -TRIGGER_ANGLE_VMAX,
        .config_mask = pid_limits,
    };
    config.pid[LIB_MOTOR_STAGE_SPEED] = (PID_Init_Config_s){
        .kp = TRIGGER_SPEED_KP,
        .ki = TRIGGER_SPEED_KI,
        .integral_limit = TRIGGER_I_MAX,
        .coef_a = TRIGGER_VARINT_A,
        .coef_b = TRIGGER_VARINT_B,
        .out_max = TRIGGER_I_MAX,
        .out_min = -TRIGGER_I_MAX,
        .config_mask = pid_limits | PID_ENABLE_CHANGING_INTEGRATION,
    };
    BSP_ASSERT_APP_CALL(LibMotorRegister(&trigger_ctrl));
    BSP_ASSERT_APP_CALL(LibMotorConfig(&trigger_ctrl, &config));
}

static LibMotorFeedback_s motor_feedback(const DrvDJIMotorBroadcast_s *motor)
{
    const DrvDJIMotorBroadcastData_s data = DrvDJIMotorBroadcastGetData(motor);
    return (LibMotorFeedback_s){
        .position = data.position,
        .speed = data.speed,
        .current = data.current,
        .timestamp_us = DaemonIsOnline(motor->daemon) ? data.timestamp_us : 0,
    };
}

static float friction_update(const LibMotorFeedback_s *feedback, float dt_s)
{
    if (!feedback->timestamp_us || command.friction_mode == FRICTION_DISABLED)
    {
        friction_ref = 0.0f;
        if (friction_ctrl.enable)
            LibMotorDisable(&friction_ctrl);
    }
    else
    {
        LibMotorEnable(&friction_ctrl);
        if (command.friction_mode == FRICTION_SPIN)
            friction_ref = FRICTION_SPEED_FULL;
        else
            friction_ref = fmaxf(0.0f, friction_ref - FRICTION_SLOWDOWN_RATE * dt_s);
    }
    return LibMotorSetRef(&friction_ctrl, friction_ref, feedback, dt_s);
}

static float slot_position(int32_t slot)
{
    return trigger.grid_origin + (float)slot * TRIGGER_STEP_RAD;
}

static bool trigger_plan(trigger_state_e state, int32_t slot, float speed_limit)
{
    const float start = (float)trigger_ctrl.data.position;
    const LibTrajJerkPlan_Request_s request = {
        .v0 = trigger_ctrl.data.speed,
        .p1 = slot_position(slot) - start,
        .vmax = speed_limit,
        .amax = TRIGGER_TRAJ_AMAX,
        .jmax = TRIGGER_TRAJ_JMAX,
    };
    if (LibTrajJerkPlan(&trigger_traj, &request) != LIB_TRAJ_JERK_PLAN_OK)
        return false;

    trigger.state = state;
    trigger.target_slot = slot;
    trigger.plan_start = start;
    return true;
}

static bool trigger_plan_visual(void)
{
    if (!isfinite(command.fire_rate) || command.fire_rate <= 0.0f || command.fire_rate > TRIGGER_FIRE_RATE_HZ)
        return false;
    const float speed = command.fire_rate * TRIGGER_STEP_RAD;
    const float delta = fabsf(speed - trigger.velocity);
    const float ramp_time = fmaxf(1.5f * delta / TRIGGER_TRAJ_AMAX, sqrtf(6.0f * delta / TRIGGER_TRAJ_JMAX));
    const float ramp_distance = 0.5f * (trigger.velocity + speed) * ramp_time;
    LibTraj_Seg_s segment;
    LibTrajReset(&trigger_traj);
    if (ramp_time > 0.0f)
    {
        LibTrajSegMakeQuarticHermite(&segment, 0.0f, trigger.velocity, 0.0f, ramp_distance, speed, ramp_time);
        if (LibTrajAppendSeg(&trigger_traj, &segment) != 0)
            return false;
    }
    LibTrajSegMakeConstJerk(&segment, ramp_distance, speed, 0.0f, 0.0f, TRIGGER_BURST_SHOTS / command.fire_rate);
    if (LibTrajAppendSeg(&trigger_traj, &segment) != 0)
        return false;

    trigger.state = TRIGGER_AUTO;
    trigger.fire_rate = command.fire_rate;
    trigger.plan_start = trigger.position;
    return true;
}

static bool trigger_start(void)
{
    trigger.visual_control = command.visual_control;
    switch (command.fire_mode)
    {
    case FIRE_MODE_SINGLE_e:
        return trigger_plan(TRIGGER_INDEX, trigger.target_slot + 1, TRIGGER_TRAJ_VMAX);
    case FIRE_MODE_TRIPLE_e:
        return trigger_plan(TRIGGER_INDEX, trigger.target_slot + 3, TRIGGER_TRAJ_VMAX);
    case FIRE_MODE_EJECT_BULLET:
        return trigger_plan(TRIGGER_INDEX, trigger.target_slot - 1, TRIGGER_TRAJ_VMAX);
    case FIRE_MODE_AUTO_e:
        if (command.visual_control)
            return trigger_plan_visual();
        return trigger_plan(TRIGGER_AUTO, trigger.target_slot + TRIGGER_BURST_SHOTS, command.fire_rate * TRIGGER_STEP_RAD);
    default:
        return false;
    }
}

static bool trigger_step(float dt_s, bool start_requested)
{
    if (trigger.state == TRIGGER_AUTO && (command.fire_mode != FIRE_MODE_AUTO_e || command.visual_control != trigger.visual_control))
    {
        const float margin = 1.5f * trigger.velocity * trigger.velocity / (2.0f * TRIGGER_TRAJ_AMAX);
        const int32_t stop_slot = (int32_t)ceilf((trigger.position + margin - trigger.grid_origin) / TRIGGER_STEP_RAD);
        if (!trigger_plan(TRIGGER_SETTLING, stop_slot, TRIGGER_TRAJ_VMAX))
            return false;
    }
    else if (trigger.state == TRIGGER_AUTO && trigger.visual_control && command.fire_rate != trigger.fire_rate)
    {
        if (!trigger_plan_visual())
            return false;
    }
    if (trigger.state == TRIGGER_IDLE)
    {
        if (!start_requested)
            return true;
        if (!trigger_start())
            return false;
    }

    LibTraj_Output_s reference;
    LibTrajStep(&trigger_traj, dt_s, &reference);
    trigger.position = trigger.plan_start + reference.position;
    trigger.velocity = reference.velocity;
    if (reference.finished)
    {
        if (trigger.state == TRIGGER_AUTO && trigger.visual_control)
            return trigger_plan_visual();
        trigger.position = slot_position(trigger.target_slot);
        trigger.velocity = 0.0f;
        if (trigger.state == TRIGGER_AUTO)
            return trigger_start();
        trigger.state = TRIGGER_IDLE;
        LibMotorReset(&trigger_ctrl);
    }
    return true;
}

static void trigger_reset(bool fault)
{
    ShootGateReset(&trigger_gate, fault);
    if (trigger_ctrl.enable)
    {
        LibTrajReset(&trigger_traj);
        LibMotorDisable(&trigger_ctrl);
    }
    trigger = (trigger_motion_t){0};
}

static float trigger_update(const LibMotorFeedback_s *feedback, bool friction_online, float dt_s, uint64_t now_us)
{
    if (!feedback->timestamp_us || !friction_online || command.friction_mode != FRICTION_SPIN)
    {
        LibFaultUpdate(&jam, false, false, now_us);
        trigger_reset(false);
        return LibMotorSetRef(&trigger_ctrl, 0.0f, feedback, dt_s);
    }
    const bool start_requested = ShootGateUpdate(&trigger_gate, &command);
#if VOFA_SHOOT_DIAG
    trigger_start_requested = start_requested;
#endif
    if (!trigger_ctrl.enable)
    {
        LibMotorSetRef(&trigger_ctrl, 0.0f, feedback, dt_s);
        LibFaultUpdate(&jam, false, false, now_us);
        if (!trigger_gate.ready)
            return 0.0f;
        trigger.grid_origin = trigger.position = (float)trigger_ctrl.data.position;
        LibMotorEnable(&trigger_ctrl);
    }
    if (!trigger_step(dt_s, start_requested))
    {
#if VOFA_SHOOT_DIAG
        plan_failed = true;
#endif
        trigger_reset(true);
        return 0.0f;
    }

    const float speed = fabsf(feedback->speed);
    const float requested = fabsf(trigger.velocity);
    trigger.friction_ff = 0.0f;
    if (requested > TRIGGER_FRICTION_FF_EPS)
    {
        float compensation = TRIGGER_FRICTION_FF;
        if (speed < TRIGGER_FRICTION_FF_STATIC_BAND)
            compensation += TRIGGER_FRICTION_FF_STATIC;
        trigger.friction_ff = copysignf(compensation, trigger.velocity);
    }
    const float current = LibMotorSetRef(&trigger_ctrl, trigger.position, feedback, dt_s);
    const bool stuck = requested > TRIGGER_STUCK_CMD_BAND && speed < TRIGGER_STUCK_SPEED_BAND + TRIGGER_STUCK_SPEED_RATIO * requested;
    if (trigger.stuck && !stuck)
        trigger_ctrl.pid[LIB_MOTOR_STAGE_SPEED].i_out = 0.0f;
    trigger.stuck = stuck;
    if (LibFaultUpdate(&jam, stuck && fabsf(current) > TRIGGER_STUCK_CUT_A, false, now_us).blocked)
    {
        trigger_reset(true);
        return 0.0f;
    }
    return current;
}

void AppShootRun(float dt, uint64_t time_stamp)
{
    xQueueReceive(cmd2shoot_queue_handle, &command, 0);
    time_stamp = DWT_GetTimeUs() / 1000u;
    const bool command_valid = ShootCommandValid(&command, time_stamp);
    if (!command_valid)
        command = (cmd2shoot_data_t){0};
#if VOFA_SHOOT_DIAG
    trigger_start_requested = false;
    plan_failed = false;
#endif

    const float dt_s = dt * 0.001f;
    const LibMotorFeedback_s friction_fb = motor_feedback(&friction_motor);
    const LibMotorFeedback_s trigger_fb = motor_feedback(&trigger_motor);
    DrvDJIMotorBroadcastSetRef(&friction_motor, friction_update(&friction_fb, dt_s));
    DrvDJIMotorBroadcastSetRef(&trigger_motor, trigger_update(&trigger_fb, friction_fb.timestamp_us != 0, dt_s, time_stamp * 1000u));
    DrvDJIMotorBroadcastGroupSend(&friction_group);
    if (TRIGGER_MOTOR_CAN != FRICTION_MOTOR_CAN)
        DrvDJIMotorBroadcastGroupSend(&trigger_group);

    const shoot2cmd_data_t feedback = {
        .timestamp_ms = time_stamp,
        .trigger_ready = trigger_ctrl.enable,
        .friction_timestamp_ms = friction_fb.timestamp_us / 1000u,
        .friction_speed_low = friction_fb.timestamp_us != 0 && friction_ref < FRICTION_SPEED_HOLE_THRESHOLD && fabsf(friction_fb.speed) < FRICTION_SPEED_HOLE_THRESHOLD,
#if VOFA_SHOOT_DIAG
        .consumed_id = trigger_gate.consumed,
        .execution_flags = (uint32_t)command_valid | ((uint32_t)(friction_fb.timestamp_us != 0) << 1) | ((uint32_t)(trigger_fb.timestamp_us != 0) << 2) |
                           ((uint32_t)trigger_gate.ready << 3) | ((uint32_t)trigger_ctrl.enable << 4) | ((uint32_t)trigger.stuck << 5) |
                           ((uint32_t)trigger.state << 6) | ((uint32_t)command.visual_control << 8) | ((uint32_t)command.friction_mode << 9) |
                           ((uint32_t)command.fire_mode << 11) | ((uint32_t)command.request_released << 14) | ((uint32_t)trigger_start_requested << 15) |
                           ((uint32_t)plan_failed << 16) | ((uint32_t)jam.filter.value << 17) | ((uint32_t)trigger_gate.fault_blocked << 18),
        .jam_count = jam.occurrence_count,
        .trigger_velocity = trigger.velocity,
        .trigger_speed = trigger_ctrl.data.speed,
        .trigger_ref = trigger_motor.ref,
        .trigger_current = trigger_fb.current,
        .friction_speed = friction_ctrl.data.speed,
#endif
    };
    xQueueOverwrite(shoot2cmd_queue_handle, &feedback);
}
