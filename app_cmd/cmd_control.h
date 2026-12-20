#ifndef CMD_CONTROL_H
#define CMD_CONTROL_H

#include "app_cmd_chassis.h"
#include "app_cmd_gimbal.h"
#include "app_cmd_shoot.h"
#include "app_cmd_visual.h"
#include "lib_arbiter.h"
#include "lib_input.h"
#include "lib_interlock.h"
#include "lib_rearm.h"
#include "lib_sequence.h"
#include "lib_traj.h"

typedef enum
{
    CMD_STOP,
    CMD_FOLLOW,
    CMD_GYRO,
    CMD_HOLE
} CmdMode;
typedef enum
{
    DRIVE_BOOST,
    DRIVE_NORMAL,
    DRIVE_FREE,
    DRIVE_DISABLED
} CmdDrive;

typedef struct
{
    bool enabled;
    bool vision;
    bool fire;
    CmdMode mode;
    CmdDrive drive;
    fire_mode_e fire_mode;
    float pitch;
    float yaw;
    float forward;
    float left;
} CmdIntent;

typedef struct
{
    LibInputSwitchInstance_s drive;
    LibInputSwitchInstance_s fire;
} CmdInput;

typedef struct
{
    uint64_t now_ms;
    CmdIntent intent;
    gimbal2cmd_data_t gimbal;
    shoot2cmd_data_t shoot;
    chassis2gimbal_data_t chassis;
    vision_recv_t vision;
    bool gimbal_online;
    bool shoot_online;
    bool chassis_online;
    bool vision_online;
} CmdSnapshot;

typedef struct
{
    CmdMode mode;
    gimbal_mode posture;
    chassis_mode chassis;
    bool vision_requested;
    bool vision_active;
    bool vision_released;
    bool vision_fire_permitted;
    cmd2shoot_data_t shoot;
} CmdDecision;

typedef struct
{
    LibArbiterInstance_s aim;
    LibInterlockInstance_s safety;
    LibInterlockResult_s safety_result;
    LibRearmInstance_s manual;
    LibSequenceInstance_s hole;
    uint64_t hole_started_ms;
    bool wheel_safe;
    bool lying;
    bool hole_aborted;
    bool request_active;
    bool request_visual;
    uint32_t request_id;
    bool initialized;
} CmdControl;

typedef struct
{
    LibTraj_Output_s pitch;
    LibTraj_Output_s yaw;
    LibTraj_Traj_s level_traj;
    bool leveling;
    bool hole;
    float edge_rate;
    bool edge_valid;
    bool enabled;
} CmdReference;

typedef struct
{
    cmd2gimbal_data_t gimbal;
    gimbal2chassis_data_t chassis;
    cmd2shoot_data_t shoot;
    vision_send_t vision;
} CmdOutput;

bool CmdInputInit(CmdInput *input);
CmdIntent CmdInputSbus(CmdInput *input, const float *channels, size_t count, bool online);
bool CmdControlInit(CmdControl *control);
CmdDecision CmdControlUpdate(CmdControl *control, const CmdSnapshot *snapshot);
bool CmdReferenceInit(CmdReference *reference);
bool CmdBuild(CmdReference *reference, const CmdSnapshot *snapshot, const CmdDecision *decision, float dt_s, CmdOutput *out);

#endif
