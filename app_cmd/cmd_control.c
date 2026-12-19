#include "cmd_control.h"
#include "app_parameter.h"
#include <math.h>

enum
{
    AIM_MANUAL,
    AIM_VISION
};
enum
{
    STOP_INPUT = 1u,
    STOP_GIMBAL = 2u,
    STOP_CHASSIS = 4u
};
enum
{
    WAIT_WHEEL,
    WAIT_POSTURE
};

static bool InputInvalid(const void *data)
{
    const CmdIntent *intent = &((const CmdSnapshot *)data)->intent;
    return !intent->enabled || intent->mode < CMD_FOLLOW || intent->mode > CMD_HOLE || (unsigned)intent->drive > DRIVE_DISABLED ||
           intent->fire_mode > FIRE_MODE_EJECT_BULLET || !LibSignalWindow(intent->pitch, -1.0f, 1.0f) || !LibSignalWindow(intent->yaw, -1.0f, 1.0f) ||
           !LibSignalWindow(intent->forward, -1.0f, 1.0f) || !LibSignalWindow(intent->left, -1.0f, 1.0f);
}

static bool GimbalUnsafe(const void *data)
{
    const CmdSnapshot *snapshot = data;
    const gimbal2cmd_data_t *feedback = &snapshot->gimbal;
    return !snapshot->gimbal_online || feedback->safety_state != GIMBAL_SAFETY_STATE_NORMAL || feedback->state > GIMBAL_STATE_LYING_e ||
           !isfinite(feedback->pitch_position) || !isfinite(feedback->pitch_vel) || !isfinite(feedback->pitch_down_position) ||
           !isfinite(feedback->yaw_position) || !isfinite(feedback->yaw_vel) || !isfinite(feedback->yaw_motor_position) || !isfinite(feedback->yaw_motor_vel);
}

static bool ChassisUnsafe(const void *data)
{
    const CmdSnapshot *snapshot = data;
    return snapshot->chassis.state != CHASSIS_STATE_NORMAL || (!snapshot->chassis_online && snapshot->intent.drive != DRIVE_DISABLED);
}

typedef struct
{
    const CmdSnapshot *snapshot;
    const CmdDecision *decision;
} AimVote;

static LibArbiterVote_s VisionVote(const void *data)
{
    const AimVote *vote = data;
    const vision_recv_t *frame = &vote->snapshot->vision;
    const bool valid = vote->decision->vision_requested && vote->snapshot->vision_online && frame->cmd_ID == VISUAL_CMD_RX &&
                       frame->appear == vision_appear_e && isfinite(frame->yaw) && isfinite(frame->pitch_base_relative) && isfinite(frame->v_yaw) &&
                       isfinite(frame->v_pitch_base_relative) && isfinite(frame->a_yaw) && isfinite(frame->a_pitch_base_relative);
    return (LibArbiterVote_s){.vote = valid ? LIB_ARBITER_TAKE : LIB_ARBITER_SKIP};
}

static LibArbiterVote_s ManualVote(const void *data)
{
    const AimVote *vote = data;
    return (LibArbiterVote_s){.vote = vote->decision->mode != CMD_STOP ? LIB_ARBITER_TAKE : LIB_ARBITER_BLOCK};
}

static bool WheelSafe(const void *ctx)
{
    return ((const CmdControl *)ctx)->wheel_safe;
}

static bool Lying(const void *ctx)
{
    return ((const CmdControl *)ctx)->lying;
}

bool CmdControlInit(CmdControl *control)
{
    static const LibInterlockRule_s safety[] = {{STOP_INPUT, InputInvalid}, {STOP_GIMBAL, GimbalUnsafe}, {STOP_CHASSIS, ChassisUnsafe}};
    static const LibArbiterRule_s aim[] = {{AIM_VISION, VisionVote}, {AIM_MANUAL, ManualVote}};
    static const LibSequenceStep_s hole[] = {
        {.id = WAIT_WHEEL, .completed = WheelSafe, .timeout_us = HOLE_SLOWDOWN_TIMEOUT_MS * 1000u},
        {.id = WAIT_POSTURE, .completed = Lying, .timeout_us = HOLE_POSTURE_TIMEOUT_MS * 1000u},
    };
    *control = (CmdControl){0};
    control->initialized =
        LibInterlockInit(&control->safety, safety, sizeof(safety) / sizeof(safety[0])) && LibArbiterInit(&control->aim, aim, sizeof(aim) / sizeof(aim[0])) &&
        LibSequenceInit(&control->hole, hole, sizeof(hole) / sizeof(hole[0]), control) && LibRearmInit(&control->manual, LIB_REARM_REQUIRE_RELEASE);
    return control->initialized;
}

static gimbal_mode Posture(CmdControl *control, const CmdSnapshot *snapshot, CmdMode mode)
{
    if (mode != CMD_HOLE)
    {
        if (mode == CMD_FOLLOW || mode == CMD_GYRO)
        {
            LibSequenceReset(&control->hole);
            control->hole_aborted = false;
        }
        else if (control->hole.status != LIB_SEQUENCE_IDLE)
        {
            LibSequenceCancel(&control->hole);
            control->hole_aborted = true;
        }
        return mode == CMD_STOP ? GIMBAL_MODE_STOP : GIMBAL_MODE_STAND;
    }
    if (control->hole.status == LIB_SEQUENCE_IDLE)
    {
        control->hole_started_ms = snapshot->now_ms;
        LibSequenceStart(&control->hole);
    }
    control->wheel_safe = snapshot->shoot_online && snapshot->shoot.friction_speed_low && snapshot->shoot.friction_timestamp_ms > control->hole_started_ms &&
                          snapshot->shoot.friction_timestamp_ms <= snapshot->now_ms &&
                          snapshot->now_ms - snapshot->shoot.friction_timestamp_ms < SHOOT_MOTOR_TIMEOUT_MS;
    control->lying = snapshot->gimbal.state == GIMBAL_STATE_LYING_e;
    if (control->hole.status == LIB_SEQUENCE_COMPLETED && (!control->wheel_safe || !control->lying))
        control->hole_aborted = true;
    if (control->hole_aborted)
        return GIMBAL_MODE_STOP;
    const LibSequenceStep_s *step = LibSequenceCurrent(&control->hole);
    if (step != NULL && step->id == WAIT_POSTURE && !control->wheel_safe)
        LibSequenceCancel(&control->hole);
    LibSequenceStatus_e status = LibSequenceUpdate(&control->hole, snapshot->now_ms * 1000u);
    if (status != LIB_SEQUENCE_RUNNING && status != LIB_SEQUENCE_COMPLETED)
        return GIMBAL_MODE_STOP;
    step = LibSequenceCurrent(&control->hole);
    if (step != NULL && step->id == WAIT_WHEEL)
        return snapshot->gimbal.state == GIMBAL_STATE_STAND_e ? GIMBAL_MODE_STAND : GIMBAL_MODE_STOP;
    return GIMBAL_MODE_HOLE;
}

static chassis_mode ChassisMode(const CmdSnapshot *snapshot, CmdMode mode)
{
    if (mode == CMD_STOP || snapshot->intent.drive == DRIVE_DISABLED)
        return CHASSIS_MODE_STOP;
    if (snapshot->intent.drive == DRIVE_FREE)
        return CHASSIS_MODE_FREE;
    if (mode == CMD_HOLE)
        return CHASSIS_MODE_HOLE;
    if (mode == CMD_GYRO && snapshot->gimbal.state == GIMBAL_STATE_STAND_e)
        return CHASSIS_MODE_GYRO;
    return CHASSIS_MODE_NORMAL;
}

static void ShootDecision(CmdControl *control, const CmdSnapshot *snapshot, CmdDecision *decision, bool upright)
{
    const CmdIntent *intent = &snapshot->intent;
    const vision_recv_t *frame = &snapshot->vision;
    cmd2shoot_data_t *output = &decision->shoot;
    output->visual_control = decision->vision_active;
    if (intent->fire_mode != FIRE_MODE_OFF_e && decision->mode != CMD_STOP)
    {
        if (decision->mode == CMD_HOLE)
            output->friction_mode = FRICTION_SLOWDOWN;
        else if (upright)
            output->friction_mode = FRICTION_SPIN;
    }
    const bool ready = output->friction_mode == FRICTION_SPIN && snapshot->shoot_online && snapshot->shoot.trigger_ready;
    const bool rate_valid = frame->shoot_rate == 1.0f || frame->shoot_rate == 2.0f || frame->shoot_rate == 3.0f;
    const LibRearmInput_s manual = {.input_valid = intent->enabled, .permission = ready && !decision->vision_active, .released = !intent->fire};
    const bool manual_armed = LibRearmUpdate(&control->manual, &manual).armed;
    decision->vision_fire_permitted = decision->vision_active && ready && isfinite(frame->shoot) && rate_valid;
    output->request_released = decision->vision_active ? isfinite(frame->shoot) && frame->shoot <= 0.5f : !intent->fire;
    if (decision->vision_fire_permitted && frame->shoot > 0.5f)
    {
        output->fire_mode = FIRE_MODE_AUTO_e;
        output->fire_rate = 2.0f * frame->shoot_rate;
    }
    else if (!decision->vision_active && manual_armed && intent->fire)
    {
        output->fire_mode = intent->fire_mode;
        output->fire_rate = TRIGGER_FIRE_RATE_HZ;
    }
    const bool active = output->fire_mode != FIRE_MODE_OFF_e;
    if (active && (!control->request_active || control->request_visual != decision->vision_active))
        ++control->request_id;
    control->request_active = active;
    control->request_visual = decision->vision_active;
    output->request_id = control->request_id;
}

CmdDecision CmdControlUpdate(CmdControl *control, const CmdSnapshot *snapshot)
{
    CmdDecision decision = {0};
    if (!control->initialized)
        return decision;
    control->safety_result = LibInterlockUpdate(&control->safety, snapshot);
    decision.mode = control->safety_result.allowed ? snapshot->intent.mode : CMD_STOP;
    decision.posture = Posture(control, snapshot, decision.mode);
    if (decision.posture == GIMBAL_MODE_STOP)
        decision.mode = CMD_STOP;
    decision.chassis = ChassisMode(snapshot, decision.mode);
    const bool upright = decision.posture == GIMBAL_MODE_STAND && decision.mode != CMD_HOLE && snapshot->gimbal.state == GIMBAL_STATE_STAND_e;
    decision.vision_requested = upright && snapshot->intent.vision;
    const LibArbiterResult_s aim = LibArbiterUpdate(&control->aim, &(AimVote){snapshot, &decision});
    decision.vision_active = aim.owner == AIM_VISION;
    decision.vision_released = aim.previous == AIM_VISION && aim.changed;
    ShootDecision(control, snapshot, &decision, upright);
    return decision;
}
