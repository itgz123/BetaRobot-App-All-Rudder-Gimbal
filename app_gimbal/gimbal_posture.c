#include "gimbal_posture.h"
#include "app_parameter.h"
#include <math.h>

typedef struct
{
    bool standing;
    bool lying;
} Endpoints;

static bool AtTop(void *ctx, const void *event)
{
    (void)ctx;
    return ((const Endpoints *)event)->standing;
}

static bool AtBottom(void *ctx, const void *event)
{
    (void)ctx;
    return ((const Endpoints *)event)->lying;
}

static bool CanFall(void *ctx, const void *event)
{
    (void)event;
    return ((const GimbalPosture *)ctx)->fall_permitted;
}

void GimbalPostureInit(GimbalPosture *posture)
{
    static const LibFsmTableTransition_s rules[] = {
        {.from = LIB_FSM_TABLE_ANY_STATE, .event = GIMBAL_MODE_STOP, .to = GIMBAL_STATE_DISABLE_e},
        {.from = LIB_FSM_TABLE_ANY_STATE, .event = GIMBAL_MODE_HOLE, .to = GIMBAL_STATE_LYING_e, .guard = AtBottom},
        {.from = LIB_FSM_TABLE_ANY_STATE, .event = GIMBAL_MODE_HOLE, .to = GIMBAL_STATE_FALLING_e, .guard = CanFall},
        {.from = LIB_FSM_TABLE_ANY_STATE, .event = LIB_FSM_TABLE_ANY_EVENT, .to = GIMBAL_STATE_STAND_e, .guard = AtTop},
        {.from = LIB_FSM_TABLE_ANY_STATE, .event = LIB_FSM_TABLE_ANY_EVENT, .to = GIMBAL_STATE_RISING_e},
    };
    const LibFsmTableConfig_s cfg = {
        .initial_state = GIMBAL_STATE_DISABLE_e, .transitions = rules, .transition_count = sizeof(rules) / sizeof(rules[0]), .ctx = posture};
    posture->fall_permitted = false;
    LibFsmTableInit(&posture->fsm, &cfg);
    LibFsmTableStart(&posture->fsm);
}

gimbal_state_e GimbalPostureUpdate(GimbalPosture *posture, gimbal_mode mode, float position, float yaw_relative)
{
    if (!isfinite(position) || !isfinite(yaw_relative) || (mode != GIMBAL_MODE_HOLE && mode != GIMBAL_MODE_STAND))
        mode = GIMBAL_MODE_STOP;
    const bool aligned = LibSignalWindow(yaw_relative, YAW_HOLE_LIMIT_MIN, YAW_HOLE_LIMIT_MAX);
    const Endpoints ends = {.lying = position <= pitchdown_position_min + GIMBAL_POSTURE_LYE_EPS,
                            .standing = position >= pitchdown_position_max - GIMBAL_POSTURE_STAND_EPS};
    posture->fall_permitted = LibSignalLatch(posture->fall_permitted, aligned, mode != GIMBAL_MODE_HOLE);
    LibFsmTableDispatch(&posture->fsm, mode, &ends);
    return (gimbal_state_e)LibFsmTableCurrent(&posture->fsm);
}

/** @brief 下 Pitch 只按机构姿态计算重力、起落速度纠偏和到顶偏置，不读取上 Pitch、Yaw 的 Stage 或力矩。 */
float GimbalPitchdownTorque(gimbal_state_e state, bool fall_permitted, float position, float speed, float base_pitch, float base_pitch_rate)
{
    if (state != GIMBAL_STATE_RISING_e && state != GIMBAL_STATE_STAND_e && state != GIMBAL_STATE_FALLING_e)
        return 0.0f;
    if (!isfinite(position) || !isfinite(speed) || !isfinite(base_pitch) || !isfinite(base_pitch_rate))
        return 0.0f;

    const float scale = (pitchdown_link_angle_max - pitchdown_link_angle_min) / (pitchdown_position_max - pitchdown_position_min);
    const float link_angle = pitchdown_link_angle_min + (position - pitchdown_position_min) * scale - base_pitch;
    const float gravity = GIMBAL_PITCHDOWN_GRAVITY * Lib_Math_Cos(link_angle);
    float velocity_torque = 0.0f;
    if (state == GIMBAL_STATE_RISING_e || state == GIMBAL_STATE_FALLING_e)
    {
        const float target_speed = state == GIMBAL_STATE_RISING_e ? GIMBAL_POSTURE_SLEW_RATE : (fall_permitted ? -GIMBAL_POSTURE_SLEW_RATE : 0.0f);
        const float reference = target_speed * scale - base_pitch_rate;
        const float measured = speed * scale - base_pitch_rate;
        velocity_torque = GIMBAL_PITCHDOWN_VEL_KV * (reference - measured);
    }
    const bool at_top = position >= pitchdown_position_max - GIMBAL_PITCHDOWN_BIAS_BAND;
    const float bias = state != GIMBAL_STATE_FALLING_e && at_top ? GIMBAL_PITCHDOWN_TORQUE_BIAS : 0.0f;
    return Lib_Math_Clamp(gravity + velocity_torque + bias, -GIMBAL_PITCHDOWN_TORQUE_MAX, GIMBAL_PITCHDOWN_TORQUE_MAX);
}

bool GimbalCommandValid(const cmd2gimbal_data_t *command, uint64_t now_ms)
{
    return (command->mode == GIMBAL_MODE_STAND || command->mode == GIMBAL_MODE_HOLE) && now_ms >= command->timestamp_ms &&
           now_ms - command->timestamp_ms < GIMBAL_CMD_TIMEOUT_MS && isfinite(command->yaw_x) && isfinite(command->yaw_v) && isfinite(command->yaw_a) &&
           isfinite(command->pitch_x) && isfinite(command->pitch_v) && isfinite(command->pitch_a);
}
