#ifndef SHOOT_GATE_H
#define SHOOT_GATE_H

#include "app_cmd_shoot.h"
#include "lib_rearm.h"

typedef struct
{
    LibRearmInstance_s manual;
    uint32_t consumed;
    bool ready;
    bool fault_blocked;
} ShootGate;

bool ShootGateInit(ShootGate *gate);
void ShootGateReset(ShootGate *gate, bool fault);
bool ShootGateUpdate(ShootGate *gate, const cmd2shoot_data_t *command);
bool ShootCommandValid(const cmd2shoot_data_t *command, uint64_t now_ms);

#endif
