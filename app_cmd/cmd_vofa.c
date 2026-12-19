#include "cmd_vofa.h"

#if VOFA_SHOOT_DIAG
#include "app_parameter.h"
#include <math.h>

static_assert(VOFA_CHANNELS == 40);

void CmdVofaPack(float *channels, const float *sbus, const CmdVofaRx *rx, const CmdSnapshot *snapshot, const CmdControl *control, const CmdDecision *decision,
                 const CmdOutput *output)
{
    const vision_recv_t *vision = &snapshot->vision;
    const cmd2shoot_data_t *command = &output->shoot;
    const shoot2cmd_data_t *feedback = &snapshot->shoot;
    const uint64_t received_ms = rx->received_us / 1000u;
    const uint32_t flags = (uint32_t)rx->sbus_online | ((uint32_t)snapshot->intent.enabled << 1) | ((uint32_t)snapshot->gimbal_online << 2) |
                           ((uint32_t)snapshot->chassis_online << 3) | ((uint32_t)snapshot->shoot_online << 4) | ((uint32_t)snapshot->vision_online << 5) |
                           ((uint32_t)decision->vision_requested << 6) | ((uint32_t)decision->vision_active << 7) | ((uint32_t)control->manual.armed << 8) |
                           ((uint32_t)decision->vision_fire_permitted << 9) | ((uint32_t)feedback->trigger_ready << 10) |
                           ((uint32_t)command->request_released << 11) | ((uint32_t)command->visual_control << 12) | ((uint32_t)rx->frame_lost << 13) |
                           ((uint32_t)rx->failsafe << 14) | ((uint32_t)rx->signal_lost << 15) |
                           ((uint32_t)(decision->mode != CMD_STOP && output->gimbal.mode == GIMBAL_MODE_STOP) << 16);
    const uint32_t modes = control->safety_result.active | ((uint32_t)decision->mode << 3) | ((uint32_t)snapshot->gimbal.state << 5) |
                           ((uint32_t)snapshot->gimbal.safety_state << 8) | ((uint32_t)(snapshot->chassis.state != CHASSIS_STATE_NORMAL) << 10) |
                           ((uint32_t)snapshot->intent.fire_mode << 11) | ((uint32_t)snapshot->intent.drive << 14);

    channels[1] = sbus[SBUS_CH_ENABLE];
    channels[2] = sbus[SBUS_CH_VISION];
    channels[3] = sbus[SBUS_CH_MODE];
    channels[4] = sbus[SBUS_CH_FIRE];
    channels[5] = sbus[SBUS_CH_CHASSIS_DRIVE];
    channels[6] = sbus[SBUS_CH_FIRE_MODE];
    channels[7] = (float)vision->cmd_ID;
    channels[8] = (float)vision->time_stamp;
    channels[9] = (float)vision->appear;
    channels[10] = (float)vision->shoot_rate_u8;
    channels[11] = vision->shoot;
    channels[12] = vision->shoot_rate;
    channels[13] = vision->yaw;
    channels[14] = vision->pitch_base_relative;
    channels[15] = vision->target_yaw;
    channels[16] = vision->target_pitch_base_relative;
    channels[17] = vision->v_yaw;
    channels[18] = vision->v_pitch_base_relative;
    channels[19] = vision->a_yaw;
    channels[20] = vision->a_pitch_base_relative;
    channels[21] = (float)vision->detect_color;
    channels[22] = rx->frames && snapshot->now_ms >= received_ms ? (float)(snapshot->now_ms - received_ms) : -1.0f;
    channels[23] = (float)rx->interval_us * 0.001f;
    channels[24] = (float)(rx->frames & 0xffffffu);
    channels[25] = (float)rx->crc_errors;
    channels[26] = (float)rx->length_errors;
    channels[27] = (float)flags;
    channels[28] = (float)modes;
    channels[29] = (float)command->friction_mode;
    channels[30] = (float)command->fire_mode;
    channels[31] = command->fire_rate;
    channels[32] = (float)(command->request_id & 0xffffffu);
    channels[33] = (float)(feedback->consumed_id & 0xffffffu);
    channels[34] = (float)feedback->execution_flags;
    channels[35] = (float)feedback->jam_count;
    channels[36] = feedback->trigger_velocity;
    channels[37] = feedback->trigger_speed;
    channels[38] = feedback->trigger_ref;
    channels[39] = feedback->trigger_current;
    channels[40] = feedback->friction_speed;
    for (size_t index = 1; index <= VOFA_CHANNELS; ++index)
    {
        if (!isfinite(channels[index]))
            channels[index] = -999999.0f;
    }
}
#endif
