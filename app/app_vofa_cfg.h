#ifndef APP_VOFA_CFG_H
#define APP_VOFA_CFG_H

#ifndef VOFA_SHOOT_DIAG
#define VOFA_SHOOT_DIAG 0
#endif

#if VOFA_SHOOT_DIAG
#define VOFA_CHANNELS 40
#define VOFA_GIMBAL_AXIS 0
#else
#define VOFA_CHANNELS 19
#define VOFA_GIMBAL_AXIS 1
#endif

#endif
