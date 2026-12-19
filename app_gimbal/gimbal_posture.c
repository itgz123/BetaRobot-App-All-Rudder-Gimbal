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

bool GimbalCommandValid(const cmd2gimbal_data_t *command, uint64_t now_ms)
{
    return (command->mode == GIMBAL_MODE_STAND || command->mode == GIMBAL_MODE_HOLE) && now_ms >= command->timestamp_ms &&
           now_ms - command->timestamp_ms < GIMBAL_CMD_TIMEOUT_MS && isfinite(command->yaw_x) && isfinite(command->yaw_v) && isfinite(command->yaw_a) &&
           isfinite(command->pitch_x) && isfinite(command->pitch_v) && isfinite(command->pitch_a);
}
