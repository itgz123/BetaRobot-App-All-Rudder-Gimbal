#include "cmd_control.h"
#include "app_parameter.h"
#include <math.h>

bool CmdInputInit(CmdInput *input)
{
    static const float drive[] = {CMD_CHASSIS_DRIVE_SEG_1, CMD_CHASSIS_DRIVE_SEG_2, CMD_CHASSIS_DRIVE_SEG_3};
    static const float fire[] = {CMD_FIRE_MODE_SEG_1, CMD_FIRE_MODE_SEG_2, CMD_FIRE_MODE_SEG_3, CMD_FIRE_MODE_SEG_4};
    return LibInputSwitchInit(&input->drive, &(LibInputSwitchConfig_s){drive, 3, 0}) && LibInputSwitchInit(&input->fire, &(LibInputSwitchConfig_s){fire, 4, 0});
}

static float Stick(float value)
{
    return fabsf(value) < CMD_JOYSTICK_DEADZONE ? 0.0f : value;
}

CmdIntent CmdInputSbus(CmdInput *input, const float *channels, size_t count, bool online)
{
    static const size_t used[] = {SBUS_CH_ENABLE,    SBUS_CH_VISION,       SBUS_CH_MODE,       SBUS_CH_FIRE,       SBUS_CH_CHASSIS_DRIVE,
                                  SBUS_CH_FIRE_MODE, SBUS_CH_GIMBAL_PITCH, SBUS_CH_GIMBAL_YAW, SBUS_CH_CHASSIS_VX, SBUS_CH_CHASSIS_VY};
    if (!online || channels == NULL)
        return (CmdIntent){0};
    for (size_t index = 0; index < sizeof(used) / sizeof(used[0]); ++index)
    {
        if (used[index] >= count || !LibSignalWindow(channels[used[index]], -1.0f, 1.0f))
            return (CmdIntent){0};
    }
    if (channels[SBUS_CH_ENABLE] <= CMD_SWITCH_HALF || !LibInputSwitchUpdate(&input->drive, channels[SBUS_CH_CHASSIS_DRIVE]) ||
        !LibInputSwitchUpdate(&input->fire, channels[SBUS_CH_FIRE_MODE]))
        return (CmdIntent){0};

    const float mode = channels[SBUS_CH_MODE];
    return (CmdIntent){.enabled = true,
                       .mode = mode < -CMD_SWITCH_HALF ? CMD_HOLE : (mode > CMD_SWITCH_HALF ? CMD_GYRO : CMD_FOLLOW),
                       .drive = (CmdDrive)input->drive.position,
                       .fire_mode = (fire_mode_e)input->fire.position,
                       .vision = channels[SBUS_CH_VISION] > CMD_SWITCH_HALF,
                       .fire = channels[SBUS_CH_FIRE] > CMD_SWITCH_HALF,
                       .pitch = Stick(channels[SBUS_CH_GIMBAL_PITCH]),
                       .yaw = -Stick(channels[SBUS_CH_GIMBAL_YAW]),
                       .forward = Stick(channels[SBUS_CH_CHASSIS_VX]),
                       .left = -Stick(channels[SBUS_CH_CHASSIS_VY])};
}
