#ifndef APP_VOFA_CFG_H
#define APP_VOFA_CFG_H

#ifndef VOFA_SHOOT_DIAG
#define VOFA_SHOOT_DIAG 0
#endif

#ifndef VOFA_GIMBAL_AXIS
#define VOFA_GIMBAL_AXIS (VOFA_SHOOT_DIAG ? 0 : 1) // 0：关闭轴录波，1：上 Pitch，2：Yaw
#endif

#define GIMBAL_VOFA_BASE_CH 1u // 单轴辨识块起始通道（从 1 开始），硬件观测紧接其后
#if VOFA_SHOOT_DIAG
#define VOFA_CHANNELS 40
#elif VOFA_GIMBAL_AXIS == 0
#define VOFA_CHANNELS 19 // IMU 标定
#elif VOFA_GIMBAL_AXIS == 1 || VOFA_GIMBAL_AXIS == 2
#define VOFA_CHANNELS (GIMBAL_VOFA_BASE_CH - 1u + 23u)
#else
#error "VOFA_GIMBAL_AXIS must be 0, 1 or 2"
#endif

#endif
