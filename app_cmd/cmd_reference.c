#include "cmd_control.h"
#include "app_parameter.h"
#include "lib_constraint.h"
#include <math.h>

bool CmdReferenceInit(CmdReference *reference)
{
    *reference = (CmdReference){0};
    const LibPlannerConfig_s pitch = {.position_mode = LIB_PLANNER_POS_LIMITED,
                                      .pos_limit_min = PITCH_POS_LIMIT_MIN,
                                      .pos_limit_max = PITCH_POS_LIMIT_MAX,
                                      .max_speed = pitch_speed,
                                      .max_acc = pitch_acceleration};
    const LibPlannerConfig_s yaw = {
        .position_mode = LIB_PLANNER_POS_WRAP, .pos_limit_min = -M_PI, .pos_limit_max = M_PI, .max_speed = yaw_speed, .max_acc = yaw_acceleration};
    return LibPlannerInit(&reference->pitch, &pitch) && LibPlannerInit(&reference->yaw, &yaw);
}

static bool LimitYaw(CmdReference *reference, const gimbal2cmd_data_t *feedback, float dt_s, LibPlannerOutput_s *yaw)
{
    if (feedback->state != GIMBAL_STATE_RISING_e && feedback->state != GIMBAL_STATE_FALLING_e && feedback->state != GIMBAL_STATE_LYING_e)
    {
        reference->edge_valid = false;
        return true;
    }
    const float joint = Lib_Math_WrapAngleNegPIToPI(feedback->yaw_motor_position - chassis_gimbal_offset);
    const float heading = Lib_Math_WrapAngleNegPIToPI(feedback->yaw_position - joint);
    const float error = Lib_Math_WrapAngleNegPIToPI(yaw->position - heading);
    LibConstraintRange_s window;
    float limited;
    if (!LibConstraintBegin(&window, YAW_HOLE_LIMIT_MIN, YAW_HOLE_LIMIT_MAX) || !LibConstraintClamp(&window, error, &limited))
        return false;
    float speed = yaw->speed;
    if (limited != error)
    {
        yaw->position = Lib_Math_WrapAngleNegPIToPI(heading + limited);
        reference->yaw.ref_position = yaw->position;
        speed = feedback->yaw_vel - feedback->yaw_motor_vel;
    }
    const float previous = reference->edge_rate;
    if (!reference->edge_valid)
        reference->edge_rate = speed;
    else if (dt_s > 0.0f)
        reference->edge_rate += dt_s / (YAW_HOLE_SPEED_LPF_TAU_S + dt_s) * (speed - previous);
    yaw->speed = reference->edge_rate;
    yaw->acceleration = reference->edge_valid && dt_s > 0.0f ? (reference->edge_rate - previous) / dt_s : 0.0f;
    reference->edge_valid = true;
    return isfinite(yaw->speed) && isfinite(yaw->acceleration);
}

static bool Aim(CmdReference *reference, const CmdSnapshot *snapshot, const CmdDecision *decision, float dt_s, cmd2gimbal_data_t *out, float *follow_rate)
{
    const gimbal2cmd_data_t *feedback = &snapshot->gimbal;
    if (decision->vision_active)
    {
        const vision_recv_t *frame = &snapshot->vision;
        reference->edge_valid = false;
        out->pitch_x = Lib_Math_Clamp(-DEG_TO_RAD(frame->pitch_base_relative), PITCH_POS_LIMIT_MIN, PITCH_POS_LIMIT_MAX);
        out->pitch_v = Lib_Math_Clamp(frame->v_pitch_base_relative, -pitch_speed, pitch_speed);
        out->pitch_a = Lib_Math_Clamp(frame->a_pitch_base_relative, -pitch_acceleration, pitch_acceleration);
        out->yaw_x = Lib_Math_WrapAngleNegPIToPI(DEG_TO_RAD(frame->yaw));
        out->yaw_v = Lib_Math_Clamp(frame->v_yaw, -yaw_speed, yaw_speed);
        out->yaw_a = Lib_Math_Clamp(frame->a_yaw, -yaw_acceleration, yaw_acceleration);
        *follow_rate = out->yaw_v;
        return isfinite(out->yaw_x) && isfinite(out->pitch_x);
    }

    const bool reset = !reference->enabled || decision->vision_released;
    const bool level = !reference->enabled || decision->mode == CMD_HOLE;
    const LibPlannerInput_s pitch_input = {.current_position = level ? 0.0f : feedback->pitch_position,
                                           .current_speed = feedback->pitch_vel,
                                           .target_cmd = level ? 0.0f : snapshot->intent.pitch,
                                           .seed = level || reset};
    const LibPlannerInput_s yaw_input = {
        .current_position = feedback->yaw_position, .current_speed = feedback->yaw_vel, .target_cmd = snapshot->intent.yaw, .seed = reset};
    LibPlannerOutput_s pitch;
    LibPlannerOutput_s yaw;
    const uint64_t now_us = snapshot->now_ms * 1000u;
    if (!LibPlannerUpdate(&reference->pitch, &pitch_input, now_us, &pitch) || !LibPlannerUpdate(&reference->yaw, &yaw_input, now_us, &yaw))
        return false;
    *follow_rate = yaw.speed;
    if (!LimitYaw(reference, feedback, dt_s, &yaw))
        return false;
    out->pitch_x = pitch.position;
    out->pitch_v = pitch.speed;
    out->pitch_a = pitch.acceleration;
    out->yaw_x = yaw.position;
    out->yaw_v = yaw.speed;
    out->yaw_a = yaw.acceleration;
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
        reference->edge_valid = false;
        return true;
    }
    float follow_rate;
    if (!Aim(reference, snapshot, decision, dt_s, &out->gimbal, &follow_rate))
    {
        reference->enabled = false;
        reference->edge_valid = false;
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
