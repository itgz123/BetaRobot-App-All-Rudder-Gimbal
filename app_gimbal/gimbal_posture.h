#ifndef GIMBAL_POSTURE_H
#define GIMBAL_POSTURE_H

#include "app_cmd_gimbal.h"
#include "lib_fsm_table.h"
#include "lib_signal.h"

typedef struct
{
    LibFsmTableInstance_s fsm;
    bool fall_permitted;
} GimbalPosture;

void GimbalPostureInit(GimbalPosture *posture);
gimbal_state_e GimbalPostureUpdate(GimbalPosture *posture, gimbal_mode mode, float position, float yaw_relative);
/** @brief 计算下 Pitch 起落机构的电机力矩 (Nm)，输入关节角 (rad)、关节速度 (rad/s) 和基座俯仰角 (rad)。 */
float GimbalPitchdownTorque(gimbal_state_e state, bool fall_permitted, float position, float speed, float base_pitch);
bool GimbalCommandValid(const cmd2gimbal_data_t *command, uint64_t now_ms);

#endif
