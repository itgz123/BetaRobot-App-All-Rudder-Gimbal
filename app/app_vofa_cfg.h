#ifndef APP_VOFA_CFG_H
#define APP_VOFA_CFG_H

#ifndef VOFA_SHOOT_DIAG
#define VOFA_SHOOT_DIAG 0
#endif

/* VOFA_CHANNELS 不含 I0 时间戳。轴控使用 I1～I19，发射诊断使用另一套通道，不能同时写。
 * VOFA_GIMBAL_AXIS：0 关闭；1 上 Pitch、2 Yaw。非零且仅一轴激励时自动跟随该轴。 */
#if VOFA_SHOOT_DIAG
#define VOFA_CHANNELS 40
#ifndef VOFA_GIMBAL_AXIS
#define VOFA_GIMBAL_AXIS 0
#endif
#else
#define VOFA_CHANNELS 19
#ifndef VOFA_GIMBAL_AXIS
#define VOFA_GIMBAL_AXIS 1
#endif
#endif

#if VOFA_GIMBAL_AXIS < 0 || VOFA_GIMBAL_AXIS > 2
#error "VOFA_GIMBAL_AXIS: 0=off, 1=pitchup, 2=yaw"
#endif

#endif
