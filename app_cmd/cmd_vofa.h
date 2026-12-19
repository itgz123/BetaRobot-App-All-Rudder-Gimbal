#ifndef CMD_VOFA_H
#define CMD_VOFA_H

#include "cmd_control.h"

#if VOFA_SHOOT_DIAG
typedef struct
{
    uint64_t received_us;
    uint64_t interval_us;
    uint32_t frames;
    uint32_t crc_errors;
    uint32_t length_errors;
    bool sbus_online;
    bool frame_lost;
    bool failsafe;
    bool signal_lost;
} CmdVofaRx;

void CmdVofaPack(float *channels, const float *sbus, const CmdVofaRx *rx, const CmdSnapshot *snapshot, const CmdControl *control, const CmdDecision *decision,
                 const CmdOutput *output);
#endif

#endif
