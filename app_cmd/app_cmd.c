/**
 * @file app_cmd.c
 * @brief 指令层：SBUS / 视觉 → 云台、底盘、发射机构
 *
 * 常数：整定参数见 app_parameter.h（速度/加速度/死区/开关阈值/链路参数），
 *       机械与硬件常数见 robot_def.h（限位/零位偏置/遥控器通道标定）。
 */

// app
#include "app_cmd.h"
#include "app_cfg.h"
#include "app.h"
#include "cmd_control.h"
#include "cmd_vofa.h"
#include "app_parameter.h"  // 整定参数（速度/加速度/死区/开关阈值/链路参数）
#include "app_proto_visual.h"
#include "robot_def.h" // 机械/硬件常数
// drv
#include "drv_comm.h"
#include "drv_daemon.h"
#include "drv_sbus.h"
#include "drv_vofa.h"
#include "comm_media_can_idseq.h"
#include "comm_media_usb_simple.h"
#include "comm_proto_ext.h"
// bsp
#include "bsp_sys_status.h"
#include "bsp_dwt.h"
#include <stdbool.h>
#include <string.h>

/* 底盘通信对话：CAN1 / IDSEQ / EXT（帧 = [0xA5][seq][汉明编码区 E][CRC8][0x5A]）。
 * CAN 差分对上的偶发位翻转先由扩展缩短汉明码（SECDED，每块纠 1 位、检 2 位）救回，
 * CRC8 再复核纠错结果（见 comm_proto_ext.h）。
 * 收发 payload 均为 13B：gimbal2chassis_data_t(13B) / chassis2gimbal_data_t(13B)：
 *   13B → 1 块 × 14B 编码区，整帧 18B（3 个 CAN 包）
 * 云台侧 tx_id = 0x100 段、rx_id = 0x110 段（底盘侧对调，见底盘 app）。
 * CAN1 是经典 CAN 总线（与电机等经典帧设备共线），故 mode 必须 CLASSIC（不可用 FD）。 */
COMM_DEF(chassis_comm, MEDIA_CAN_IDSEQ, EXT, EXT, chassis2gimbal_data_t, 13, gimbal2chassis_data_t, 13, UNPACK_IN_ISR);

/* 视觉通信对话：USB_SIMPLE / VISUAL（接收 payload 48B / 发送 payload 55B，
 * 整帧 50B / 57B ≤ 64B，单包免序号透传）。 */
COMM_DEF(vis_comm, MEDIA_USB_SIMPLE, VISUAL, VISUAL, vision_recv_t, 48, vision_send_t, 55, UNPACK_IN_ISR);

SBUS_INSTANCE_DEF(sbus_inst);         // sbus实例
static CmdInput input;
static CmdControl control;
static CmdReference reference;
static CmdSnapshot snapshot;
static CmdDecision decision;
static CmdOutput output;
static SBUS_Data_t remote;
static chassis2gimbal_data_t chassis_rx;
static bool chassis_received;
static vision_recv_t vision_rx;
static bool vision_received;
static volatile uint64_t vision_rx_interval_us;
static LibSignalFreshness_s gimbal_feedback;
static LibSignalFreshness_s shoot_feedback;
#if VOFA_SHOOT_DIAG
static uint32_t vision_frames;
static CmdVofaRx telemetry_rx;
static float telemetry[VOFA_CHANNELS + 1];
#endif

static void ChassisRecvOnFrame(const uint8_t *payload)
{
    memcpy(&chassis_rx, payload, sizeof(chassis_rx));
    chassis_received = true;
}

static void VisionRecvOnFrame(const uint8_t *payload)
{
    static uint64_t previous_us;
    const uint64_t now_us = vis_comm_media.base.daemon->last_reload_us;
    vision_rx_interval_us = previous_us ? now_us - previous_us : 0;
    previous_us = now_us;
    memcpy(&vision_rx, payload, sizeof(vision_rx));
    vision_received = true;
#if VOFA_SHOOT_DIAG
    ++vision_frames;
#endif
}

static void ReadSnapshot(void)
{
    if (xQueueReceive(gimbal2cmd_queue_handle, &snapshot.gimbal, 0) == pdTRUE)
        LibSignalMark(&gimbal_feedback, snapshot.gimbal.timestamp_ms * 1000u);
    if (xQueueReceive(shoot2cmd_queue_handle, &snapshot.shoot, 0) == pdTRUE)
        LibSignalMark(&shoot_feedback, snapshot.shoot.timestamp_ms * 1000u);

    taskENTER_CRITICAL();
    remote = sbus_inst.sbus_data;
    const bool online = DaemonIsOnline(sbus_inst.daemon) && !sbus_inst.signal_lost;
    snapshot.chassis = chassis_rx;
    snapshot.chassis_online = chassis_received && DaemonIsOnline(chassis_comm_media.base.daemon);
    snapshot.vision = vision_rx;
    snapshot.vision_online = vision_received && DaemonIsOnline(vis_comm_media.base.daemon);
#if VOFA_SHOOT_DIAG
    telemetry_rx = (CmdVofaRx){.received_us = vis_comm_media.base.daemon->last_reload_us,
                               .interval_us = vision_rx_interval_us,
                               .frames = vision_frames,
                               .crc_errors = vis_comm_rx_proto.rx_err,
                               .length_errors = vis_comm_media.lost_frames,
                               .sbus_online = online,
                               .frame_lost = remote.frame_lost,
                               .failsafe = remote.failsafe,
                               .signal_lost = sbus_inst.signal_lost};
#endif
    taskEXIT_CRITICAL();

    const uint64_t now_ms = DWT_GetTimeUs() / 1000u;
    snapshot.now_ms = now_ms;
    snapshot.gimbal_online = LibSignalFresh(&gimbal_feedback, now_ms * 1000u, CMD_FEEDBACK_TIMEOUT_MS * 1000u);
    snapshot.shoot_online = LibSignalFresh(&shoot_feedback, now_ms * 1000u, CMD_FEEDBACK_TIMEOUT_MS * 1000u);
    snapshot.intent = CmdInputSbus(&input, remote.ch, SBUS_CHANNEL_COUNT, online);
    /* 调试时保留总使能和姿态档位，下 Pitch 仍按原过洞流程起落。屏蔽摇杆、底盘、发射和视觉。 */
    if (GIMBAL_TEST_ACTIVE)
    {
        snapshot.intent = (CmdIntent){.enabled = snapshot.intent.enabled && !remote.failsafe && !remote.frame_lost,
                                      .mode = snapshot.intent.mode,
                                      .drive = DRIVE_DISABLED};
    }
}

static void Publish(void)
{
    xQueueOverwrite(cmd2gimbal_queue_handle, &output.gimbal);
    xQueueOverwrite(cmd2shoot_queue_handle, &output.shoot);
    CommSend(&chassis_comm, (uint8_t *)&output.chassis);
    CommSend(&vis_comm, (uint8_t *)&output.vision);
}

void AppCmdInit(void)
{
    // 注册 SBUS（仅硬件绑定）
    BSP_ASSERT_APP_CALL(SBUSRegister(&sbus_inst));

    // 配置 SBUS（硬件映射 + 运行参数）
    SBUS_Config_s sbus_cfg = {
        .uart_e = UART_SBUS,
        .daemon_reload = SBUS_DAEMON_RELOAD_MS,
        .daemon_fault = DAEMON_FAULT_NONE,
        .lost_timeout_ms = SBUS_LOST_TIMEOUT_MS,
        // 通道原始值范围（SBUS 协议标准值，换遥控器/重新校准时改这里）
        .ch_range =
            {
                .ch_min = FS_SBUS_CH_MIN,
                .ch_max = FS_SBUS_CH_MAX,
                .ch_center = FS_SBUS_CH_CENTER,
            },
    };
    BSP_ASSERT_APP_CALL(SBUSConfig(&sbus_inst, &sbus_cfg));

    if (!CmdInputInit(&input) || !CmdReferenceInit(&reference) || !CmdControlInit(&control))
        BSP_ASSERT_APP();

    // 底盘通信（CAN1 / IDSEQ / EXT）：登记 + 配置介质（ID 段/帧格式）+ 链路看门狗。
    // 一个实例双向：云台在 tx_id 段发、rx_id 段收（idseq 后端已支持收发异段）。
    CommMediaCanIdseqConfig_s chassis_comm_media_cfg = {
        .can_e = CHASSIS_COMM_CAN,
        .tx_id = CHASSIS_COMM_TX_ID, /* 云台→底盘 ID 段基址 */
        .rx_id = CHASSIS_COMM_RX_ID, /* 底盘→云台 ID 段基址 */
        .frame_type = CAN_STANDARD_DATA_FRAME,
        .mode = CAN_FRAME_FORMAT_CLASSIC, /* 与经典 CAN 设备共线，不可用 FD */
        .timeout_ms = CHASSIS_COMM_CAN_TIMEOUT_MS,
    };
    CommConfig_s chassis_comm_cfg = {
        .media_cfg = &chassis_comm_media_cfg, /* CAN 后端必须有介质配置（ID 段在此写入） */
        .on_frame = ChassisRecvOnFrame,
        .daemon_fault = DAEMON_FAULT_NONE,
        .daemon_reload = CHASSIS_COMM_DAEMON_RELOAD_MS,
    };
    BSP_ASSERT_APP_CALL(CommRegister(&chassis_comm));
    BSP_ASSERT_APP_CALL(CommConfig(&chassis_comm, &chassis_comm_cfg));

    CommConfig_s vision_cfg = {
        .media_cfg = &(USB_Config_s){0},
        .on_frame = VisionRecvOnFrame,
        .daemon_fault = DAEMON_FAULT_NONE,
        .daemon_reload = VISION_TIMEOUT_MS,
    };
    BSP_ASSERT_APP_CALL(CommProtoRegisterBackend(&g_visual_backend));
    BSP_ASSERT_APP_CALL(CommRegister(&vis_comm));
    BSP_ASSERT_APP_CALL(CommConfig(&vis_comm, &vision_cfg));
}

void AppCmdRun(float dt, uint64_t time_stamp)
{
    (void)time_stamp;
    ReadSnapshot();
    decision = CmdControlUpdate(&control, &snapshot);
    if (!CmdBuild(&reference, &snapshot, &decision, dt * 0.001f, &output))
    {
        LibRearmReset(&control.manual);
        decision.vision_fire_permitted = false;
    }
    Publish();
#if VOFA_SHOOT_DIAG
    CmdVofaPack(telemetry, remote.ch, &telemetry_rx, &snapshot, &control, &decision, &output);
    for (uint8_t channel = 1; channel <= VOFA_CHANNELS; ++channel)
        VofaSetChannel(channel, telemetry[channel]);
    VofaSend();
#endif
}
