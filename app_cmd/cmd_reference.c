#include "cmd_control.h"
#include "app_parameter.h"
#include "lib_constraint.h"
#include "lib_traj_jerk.h"
#include <math.h>

static const LibTrajJerkVelocityLimits_s pitch_limits = {
    .vmax = pitch_speed, .amax = pitch_acceleration, .jmax = pitch_jerk, .position_min = PITCH_POS_LIMIT_MIN, .position_max = PITCH_POS_LIMIT_MAX};
static const LibTrajJerkVelocityLimits_s yaw_limits = {.vmax = yaw_speed, .amax = yaw_acceleration, .jmax = yaw_jerk};

bool CmdReferenceInit(CmdReference *reference)
{
    if (reference == NULL)
        return false;
    *reference = (CmdReference){0};
    return LibTrajJerkVelocityStep(&reference->pitch, &pitch_limits, 0.0f, 0.0f) == LIB_TRAJ_JERK_PLAN_OK &&
           LibTrajJerkVelocityStep(&reference->yaw, &yaw_limits, 0.0f, 0.0f) == LIB_TRAJ_JERK_PLAN_OK;
}

static bool PitchStep(CmdReference *reference, float stick, bool hole, bool start_level, float dt_s)
{
    LibTraj_Output_s *pitch = &reference->pitch;
    if (!hole && stick != 0.0f)
        reference->leveling = false;
    else if (start_level)
    {
        LibTrajReset(&reference->level_traj);
        reference->leveling = true;
    }
    if (!reference->leveling)
        return LibTrajJerkVelocityStep(pitch, &pitch_limits, hole ? 0.0f : stick * pitch_speed, dt_s) == LIB_TRAJ_JERK_PLAN_OK;

    if (LibTrajIsEmpty(&reference->level_traj))
    {
        if (pitch->velocity != 0.0f || pitch->acceleration != 0.0f)
            return LibTrajJerkVelocityStep(pitch, &pitch_limits, 0.0f, dt_s) == LIB_TRAJ_JERK_PLAN_OK;
        const LibTrajJerkPlan_Request_s request = {.p0 = pitch->position, .vmax = pitch_speed, .amax = pitch_acceleration, .jmax = pitch_jerk};
        if (LibTrajJerkPlan(&reference->level_traj, &request) != LIB_TRAJ_JERK_PLAN_OK)
            return false;
    }
    LibTrajStep(&reference->level_traj, dt_s, pitch);
    if (pitch->finished)
    {
        *pitch = (LibTraj_Output_s){.finished = 1};
        reference->leveling = false;
    }
    return isfinite(pitch->position) && isfinite(pitch->velocity) && isfinite(pitch->acceleration);
}

static float SlewVelocity(float previous, float target, const LibTrajJerkVelocityLimits_s *limits, float dt_s)
{
    const float step = limits->amax * dt_s;
    return Lib_Math_Clamp(Lib_Math_Clamp(target, -limits->vmax, limits->vmax), previous - step, previous + step);
}

static bool LimitYaw(CmdReference *reference, const gimbal2cmd_data_t *feedback, float dt_s, LibTraj_Output_s *yaw)
{
    float target = yaw->velocity;
    if (feedback->state == GIMBAL_STATE_RISING_e || feedback->state == GIMBAL_STATE_FALLING_e || feedback->state == GIMBAL_STATE_LYING_e)
    {
        const float joint = Lib_Math_WrapAngleNegPIToPI(feedback->yaw_motor_position - chassis_gimbal_offset);
        const float heading = Lib_Math_WrapAngleNegPIToPI(feedback->yaw_position - joint);
        const float error = Lib_Math_WrapAngleNegPIToPI(yaw->position - heading);
        LibConstraintRange_s window;
        float limited;
        if (!LibConstraintBegin(&window, YAW_HOLE_LIMIT_MIN, YAW_HOLE_LIMIT_MAX) || !LibConstraintClamp(&window, error, &limited))
            return false;
        if (limited != error)
        {
            yaw->position = Lib_Math_WrapAngleNegPIToPI(heading + limited);
            reference->yaw.position = yaw->position;
            const float edge = feedback->yaw_vel - feedback->yaw_motor_vel;
            if (!isfinite(edge))
                return false;
            target = reference->yaw_rate + dt_s / (YAW_HOLE_SPEED_LPF_TAU_S + dt_s) * (edge - reference->yaw_rate);
            yaw->acceleration = 0.0f;
            yaw->jerk = 0.0f;
        }
    }
    reference->yaw_rate = SlewVelocity(reference->yaw_rate, target, &yaw_limits, dt_s);
    yaw->velocity = reference->yaw_rate;
    return isfinite(yaw->velocity) && isfinite(yaw->acceleration);
}

static bool Aim(CmdReference *reference, const CmdSnapshot *snapshot, const CmdDecision *decision, float dt_s, cmd2gimbal_data_t *out, float *follow_rate)
{
    const gimbal2cmd_data_t *feedback = &snapshot->gimbal;
    if (!isfinite(dt_s) || dt_s < 0.0f)
        return false;
    dt_s = fminf(dt_s, GIMBAL_CTRL_DT_MAX_S);
    const bool reset = !reference->enabled || decision->vision_released;
    if (reset)
    {
        if (!reference->enabled)
        {
            reference->yaw_rate = Lib_Math_Clamp(feedback->yaw_vel, -yaw_speed, yaw_speed);
            reference->pitch.velocity = Lib_Math_Clamp(feedback->pitch_vel, -pitch_speed, pitch_speed);
        }
        reference->leveling = false;
        reference->yaw = (LibTraj_Output_s){.position = feedback->yaw_position, .velocity = reference->yaw_rate};
        reference->pitch = (LibTraj_Output_s){.position = Lib_Math_Clamp(feedback->pitch_position, PITCH_POS_LIMIT_MIN, PITCH_POS_LIMIT_MAX),
                                              .velocity = reference->pitch.velocity};
        dt_s = 0.0f;
    }
    if (decision->vision_active)
    {
        const vision_recv_t *frame = &snapshot->vision;
        out->pitch_x = Lib_Math_Clamp(-DEG_TO_RAD(frame->pitch_base_relative), PITCH_POS_LIMIT_MIN, PITCH_POS_LIMIT_MAX);
        out->pitch_v = SlewVelocity(reference->pitch.velocity, frame->v_pitch_base_relative, &pitch_limits, dt_s);
        out->pitch_a = Lib_Math_Clamp(frame->a_pitch_base_relative, -pitch_acceleration, pitch_acceleration);
        out->yaw_x = Lib_Math_WrapAngleNegPIToPI(DEG_TO_RAD(frame->yaw));
        out->yaw_v = SlewVelocity(reference->yaw_rate, frame->v_yaw, &yaw_limits, dt_s);
        out->yaw_a = Lib_Math_Clamp(frame->a_yaw, -yaw_acceleration, yaw_acceleration);
        reference->pitch.velocity = out->pitch_v;
        reference->yaw_rate = out->yaw_v;
        *follow_rate = out->yaw_v;
        return isfinite(out->yaw_x) && isfinite(out->pitch_x) && isfinite(out->yaw_v) && isfinite(out->pitch_v) && isfinite(out->yaw_a) &&
               isfinite(out->pitch_a);
    }

    const bool hole = decision->mode == CMD_HOLE;
    const bool start_level = !reference->enabled || (hole && (!reference->hole || reset));
    reference->hole = hole;
    if (!PitchStep(reference, snapshot->intent.pitch, hole, start_level, dt_s) ||
        LibTrajJerkVelocityStep(&reference->yaw, &yaw_limits, snapshot->intent.yaw * yaw_speed, dt_s) != LIB_TRAJ_JERK_PLAN_OK)
        return false;
    reference->yaw.position = Lib_Math_WrapAngleNegPIToPI(reference->yaw.position);
    LibTraj_Output_s yaw = reference->yaw;
    *follow_rate = yaw.velocity;
    if (!LimitYaw(reference, feedback, dt_s, &yaw))
        return false;
    out->pitch_x = reference->pitch.position;
    out->pitch_v = reference->pitch.velocity;
    out->pitch_a = reference->pitch.acceleration;
    out->pitch_j = reference->pitch.jerk;
    out->yaw_x = yaw.position;
    out->yaw_v = yaw.velocity;
    out->yaw_a = yaw.acceleration;
    out->yaw_j = yaw.jerk;
    return true;
}

bool CmdBuild(CmdReference *reference, const CmdSnapshot *snapshot, const CmdDecision *decision, float dt_s, CmdOutput *out)
{
    *out = (CmdOutput){0};
    out->vision.cmd_ID = VISUAL_CMD_TX;
    out->vision.time_stamp = (uint32_t)snapshot->now_ms;
    out->gimbal.timestamp_ms = snapshot->now_ms;
    out->shoot.timestamp_ms = snapshot->now_ms;
    if (snapshot->gimbal_online && snapshot->gimbal.safety_state == GIMBAL_SAFETY_STATE_NORMAL)
    {
        out->vision.yaw = RAD_TO_DEG(snapshot->gimbal.yaw_position);
        out->vision.pitch_base_relative = -RAD_TO_DEG(snapshot->gimbal.pitch_position);
        out->vision.pitch_down = RAD_TO_DEG(snapshot->gimbal.pitch_down_position);
        out->vision.yaw_vel = snapshot->gimbal.yaw_vel;
        out->vision.pitch_base_relative_vel = snapshot->gimbal.pitch_vel;
    }
    if (decision->mode == CMD_STOP)
    {
        reference->enabled = false;
        return true;
    }
    float follow_rate;
    if (!Aim(reference, snapshot, decision, dt_s, &out->gimbal, &follow_rate))
    {
        reference->enabled = false;
        out->gimbal = (cmd2gimbal_data_t){.timestamp_ms = snapshot->now_ms};
        return false;
    }
    reference->enabled = true;
    out->gimbal.mode = decision->posture;
    out->shoot = decision->shoot;
    out->shoot.timestamp_ms = snapshot->now_ms;
    out->vision.mode = decision->vision_requested ? vision_mode_auto_aim_e : vision_mode_idle_e;
    if (decision->chassis != CHASSIS_MODE_STOP)
    {
        out->chassis.mode_boost = CHASSIS_COMM_PACK_MODE_BOOST(decision->chassis, snapshot->intent.drive == DRIVE_BOOST);
        out->chassis.vx = snapshot->intent.forward * chassis_translate_speed;
        out->chassis.vy = snapshot->intent.left * chassis_translate_speed;
        if (decision->chassis == CHASSIS_MODE_NORMAL || decision->chassis == CHASSIS_MODE_HOLE)
            out->chassis.w = chassis_follow_ff * follow_rate;
    }
    return true;
}
