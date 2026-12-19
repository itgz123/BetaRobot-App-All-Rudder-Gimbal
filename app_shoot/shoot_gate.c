#include "shoot_gate.h"
#include "app_parameter.h"
#include <math.h>

bool ShootGateInit(ShootGate *gate)
{
    *gate = (ShootGate){0};
    return LibRearmInit(&gate->manual, LIB_REARM_REQUIRE_RELEASE);
}

void ShootGateReset(ShootGate *gate, bool fault)
{
    LibRearmReset(&gate->manual);
    gate->ready = false;
    gate->fault_blocked |= fault;
}

bool ShootGateUpdate(ShootGate *gate, const cmd2shoot_data_t *command)
{
    const bool pressed = command->fire_mode != FIRE_MODE_OFF_e;
    const bool released = !pressed && command->request_released;
    const bool spin = command->friction_mode == FRICTION_SPIN;
    if (spin && released)
        gate->fault_blocked = false;
    const bool permitted = spin && !gate->fault_blocked;
    const LibRearmInput_s input = {.input_valid = true, .permission = permitted && !command->visual_control, .released = released};
    const bool manual_ready = LibRearmUpdate(&gate->manual, &input).armed;
    gate->ready = command->visual_control ? permitted : manual_ready;
    const bool start = gate->ready && (command->visual_control ? command->fire_mode == FIRE_MODE_AUTO_e : pressed && command->request_id != gate->consumed);
    gate->consumed = command->request_id;
    return start;
}

bool ShootCommandValid(const cmd2shoot_data_t *command, uint64_t now_ms)
{
    return now_ms >= command->timestamp_ms && now_ms - command->timestamp_ms < SHOOT_CMD_TIMEOUT_MS && command->friction_mode <= FRICTION_SLOWDOWN &&
           command->fire_mode <= FIRE_MODE_EJECT_BULLET &&
           (command->fire_mode != FIRE_MODE_AUTO_e ||
            (isfinite(command->fire_rate) && command->fire_rate > 0.0f && command->fire_rate <= TRIGGER_FIRE_RATE_HZ));
}
