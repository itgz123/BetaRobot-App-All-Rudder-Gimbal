#include "cmd_control.h"
#include "cmd_vofa.h"
#include "gimbal_posture.h"
#include "shoot_gate.h"
#include "app_parameter.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static_assert(sizeof(gimbal2chassis_data_t) == 13 && sizeof(chassis2gimbal_data_t) == 13);
static_assert(sizeof(vision_recv_t) == 48 && sizeof(vision_send_t) == 55);
/* 01 可同时配置在多轴，18 走正常控制；停用的 04、05 不得占用激励轴。 */
static_assert(!GIMBAL_STAGE_EXCITES(4) && !GIMBAL_STAGE_EXCITES(5));
static_assert(!GIMBAL_STAGE_EXCITES(AXIS_LITE_STAGE_FEEDBACK_CHECK) && !GIMBAL_STAGE_EXCITES(AXIS_LITE_STAGE_NORMAL));
static_assert(GIMBAL_STAGE_EXCITES(AXIS_LITE_STAGE_TORQUE_CHECK) && GIMBAL_STAGE_EXCITES(AXIS_LITE_STAGE_BENCHMARK));

static CmdSnapshot Ready(void)
{
    return (CmdSnapshot){.intent = {.enabled = true, .drive = DRIVE_NORMAL, .mode = CMD_FOLLOW, .fire_mode = FIRE_MODE_SINGLE_e},
                         .gimbal = {.state = GIMBAL_STATE_STAND_e, .yaw_position = 1, .pitch_position = 0.1f, .yaw_motor_position = chassis_gimbal_offset},
                         .chassis_online = true,
                         .shoot = {.trigger_ready = 1},
                         .gimbal_online = true,
                         .shoot_online = true};
}

static void TestInput(void)
{
    CmdInput input;
    assert(CmdInputInit(&input));
    float channels[16] = {[SBUS_CH_CHASSIS_VY] = 0.5f, [SBUS_CH_ENABLE] = 1, [SBUS_CH_MODE] = -1, [SBUS_CH_FIRE_MODE] = -0.25f};
    CmdIntent intent = CmdInputSbus(&input, channels, 16, true);
    assert(intent.enabled && intent.mode == CMD_HOLE && intent.fire_mode == FIRE_MODE_TRIPLE_e && intent.left == -0.5f);
    assert(!CmdInputSbus(&input, channels, 16, false).enabled);
    channels[SBUS_CH_MODE] = NAN;
    assert(!CmdInputSbus(&input, channels, 16, true).enabled);
    assert(!CmdInputSbus(&input, channels, 2, true).enabled);
}

static void TestPosture(void)
{
    GimbalPosture posture;
    GimbalPostureInit(&posture);
    const float mid = 0.5f * pitchdown_position_max;
    const float outside = YAW_HOLE_LIMIT_MAX + 0.2f;
    assert(GimbalPostureUpdate(&posture, GIMBAL_MODE_HOLE, mid, outside) == GIMBAL_STATE_RISING_e);
    assert(GimbalPostureUpdate(&posture, GIMBAL_MODE_HOLE, pitchdown_position_max, outside) == GIMBAL_STATE_STAND_e);
    assert(GimbalPostureUpdate(&posture, GIMBAL_MODE_HOLE, pitchdown_position_max, 0) == GIMBAL_STATE_FALLING_e);
    assert(GimbalPostureUpdate(&posture, GIMBAL_MODE_HOLE, mid, outside) == GIMBAL_STATE_FALLING_e);
    assert(GimbalPostureUpdate(&posture, GIMBAL_MODE_STAND, mid, outside) == GIMBAL_STATE_RISING_e && !posture.fall_permitted);
    assert(GimbalPostureUpdate(&posture, GIMBAL_MODE_HOLE, pitchdown_position_min, outside) == GIMBAL_STATE_LYING_e);
    assert(GimbalPostureUpdate(&posture, GIMBAL_MODE_STOP, mid, 0) == GIMBAL_STATE_DISABLE_e);
    assert(GimbalPostureUpdate(&posture, GIMBAL_MODE_STAND, NAN, 0) == GIMBAL_STATE_DISABLE_e);
    cmd2gimbal_data_t command = {.mode = GIMBAL_MODE_STAND, .timestamp_ms = 100};
    assert(GimbalCommandValid(&command, 100) && !GimbalCommandValid(&command, 100 + GIMBAL_CMD_TIMEOUT_MS));
    command.yaw_v = NAN;
    assert(!GimbalCommandValid(&command, 101));
}

/** @brief 下 Pitch 不依赖轴控：验证实际连杆角补偿、起落方向、到顶偏置、卸力和最终限幅。 */
static void TestPitchdownTorque(void)
{
    const float top = pitchdown_position_max;
    const float bottom = pitchdown_position_min;
    const float scale = (pitchdown_link_angle_max - pitchdown_link_angle_min) / (top - bottom);
    const float base_pitch = 0.15f;
    const float gravity = GIMBAL_PITCHDOWN_GRAVITY * cosf(pitchdown_link_angle_max - base_pitch);
    const float velocity = GIMBAL_PITCHDOWN_VEL_KV * GIMBAL_POSTURE_SLEW_RATE * scale;
    assert(fabsf(GimbalPitchdownTorque(GIMBAL_STATE_RISING_e, false, bottom, 0, pitchdown_link_angle_min, 0.3f) -
                 (GIMBAL_PITCHDOWN_GRAVITY + velocity)) < 1e-5f);
    assert(fabsf(GimbalPitchdownTorque(GIMBAL_STATE_STAND_e, false, top, 0, base_pitch, 0) - (gravity + GIMBAL_PITCHDOWN_TORQUE_BIAS)) < 1e-5f);
    assert(fabsf(GimbalPitchdownTorque(GIMBAL_STATE_FALLING_e, true, top, 0, base_pitch, 0.3f) - (gravity - velocity)) < 1e-5f);
    assert(fabsf(GimbalPitchdownTorque(GIMBAL_STATE_FALLING_e, false, top, 0, base_pitch, 0) - gravity) < 1e-5f);
    assert(GimbalPitchdownTorque(GIMBAL_STATE_RISING_e, false, bottom, -20, 0, 0) == GIMBAL_PITCHDOWN_TORQUE_MAX);
    assert(GimbalPitchdownTorque(GIMBAL_STATE_FALLING_e, true, top, 20, 0, 0) == -GIMBAL_PITCHDOWN_TORQUE_MAX);
    assert(GimbalPitchdownTorque(GIMBAL_STATE_LYING_e, true, bottom, 0, 0, 0) == 0);
    assert(GimbalPitchdownTorque(GIMBAL_STATE_DISABLE_e, false, top, 0, 0, 0) == 0);
    assert(GimbalPitchdownTorque(GIMBAL_STATE_STAND_e, false, top, 0, NAN, 0) == 0);
}

static void TestHole(void)
{
    CmdControl control;
    assert(CmdControlInit(&control));
    CmdSnapshot snapshot = Ready();
    snapshot.intent.mode = CMD_HOLE;
    snapshot.intent.vision = true;
    CmdDecision result = CmdControlUpdate(&control, &snapshot);
    assert(result.chassis == CHASSIS_MODE_HOLE && result.posture == GIMBAL_MODE_STAND && !result.vision_requested);
    assert(result.shoot.friction_mode == FRICTION_SLOWDOWN && result.shoot.fire_mode == FIRE_MODE_OFF_e);
    snapshot.shoot.friction_speed_low = 1;
    snapshot.shoot_online = false;
    assert(CmdControlUpdate(&control, &snapshot).posture == GIMBAL_MODE_STAND);
    snapshot.now_ms = HOLE_SLOWDOWN_TIMEOUT_MS;
    assert(CmdControlUpdate(&control, &snapshot).mode == CMD_STOP && control.hole.status == LIB_SEQUENCE_TIMEOUT);
    snapshot.shoot_online = true;
    snapshot.gimbal_online = false;
    assert(CmdControlUpdate(&control, &snapshot).mode == CMD_STOP);
    snapshot.gimbal_online = true;
    assert(CmdControlUpdate(&control, &snapshot).mode == CMD_STOP);
    snapshot.intent.mode = CMD_FOLLOW;
    assert(CmdControlUpdate(&control, &snapshot).mode == CMD_FOLLOW);
    snapshot.intent.mode = CMD_HOLE;
    snapshot.shoot.friction_timestamp_ms = snapshot.now_ms;
    assert(CmdControlUpdate(&control, &snapshot).posture == GIMBAL_MODE_STAND);
    snapshot.now_ms += 2;
    assert(CmdControlUpdate(&control, &snapshot).posture == GIMBAL_MODE_STAND);
    snapshot.shoot.friction_timestamp_ms = snapshot.now_ms;
    assert(CmdControlUpdate(&control, &snapshot).posture == GIMBAL_MODE_HOLE);
    snapshot.gimbal.state = GIMBAL_STATE_FALLING_e;
    CmdControlUpdate(&control, &snapshot);
    snapshot.now_ms += HOLE_POSTURE_TIMEOUT_MS;
    snapshot.shoot.friction_timestamp_ms = snapshot.now_ms;
    assert(CmdControlUpdate(&control, &snapshot).mode == CMD_STOP && control.hole.status == LIB_SEQUENCE_TIMEOUT);
    snapshot.intent.mode = CMD_GYRO;
    result = CmdControlUpdate(&control, &snapshot);
    assert(result.posture == GIMBAL_MODE_STAND && result.chassis == CHASSIS_MODE_NORMAL && !result.vision_requested);
    snapshot.gimbal.state = GIMBAL_STATE_STAND_e;
    assert(CmdControlUpdate(&control, &snapshot).chassis == CHASSIS_MODE_GYRO);
    snapshot.intent.mode = CMD_HOLE;
    assert(CmdControlUpdate(&control, &snapshot).posture == GIMBAL_MODE_STAND);
    snapshot.now_ms += 2;
    snapshot.shoot.friction_timestamp_ms = snapshot.now_ms;
    assert(CmdControlUpdate(&control, &snapshot).posture == GIMBAL_MODE_HOLE);
    snapshot.gimbal.state = GIMBAL_STATE_LYING_e;
    assert(CmdControlUpdate(&control, &snapshot).posture == GIMBAL_MODE_HOLE && control.hole.status == LIB_SEQUENCE_COMPLETED);
    snapshot.now_ms += 10000;
    snapshot.shoot.friction_timestamp_ms = snapshot.now_ms;
    assert(CmdControlUpdate(&control, &snapshot).mode == CMD_HOLE);
    snapshot.shoot_online = false;
    assert(CmdControlUpdate(&control, &snapshot).mode == CMD_STOP);
    snapshot.shoot_online = true;
    assert(CmdControlUpdate(&control, &snapshot).mode == CMD_STOP);
    snapshot.intent.enabled = false;
    assert(CmdControlUpdate(&control, &snapshot).mode == CMD_STOP && control.hole_aborted);
    snapshot.intent.enabled = true;
    assert(CmdControlUpdate(&control, &snapshot).mode == CMD_STOP);
    snapshot.intent.mode = CMD_FOLLOW;
    assert(CmdControlUpdate(&control, &snapshot).mode == CMD_FOLLOW && !control.hole_aborted);
    snapshot.intent.mode = CMD_HOLE;
    assert(CmdControlUpdate(&control, &snapshot).posture == GIMBAL_MODE_STOP);
    snapshot.gimbal.state = GIMBAL_STATE_DISABLE_e;
    assert(CmdControlUpdate(&control, &snapshot).posture == GIMBAL_MODE_STOP);
    snapshot.now_ms += 2;
    snapshot.shoot.friction_timestamp_ms = snapshot.now_ms;
    assert(CmdControlUpdate(&control, &snapshot).posture == GIMBAL_MODE_HOLE);
    snapshot.gimbal.state = GIMBAL_STATE_LYING_e;
    snapshot.shoot.friction_speed_low = false;
    assert(CmdControlUpdate(&control, &snapshot).mode == CMD_STOP && control.hole.status == LIB_SEQUENCE_CANCELLED);
    snapshot.shoot.friction_speed_low = true;
    assert(CmdControlUpdate(&control, &snapshot).mode == CMD_STOP);
}

static void TestInterlocks(void)
{
    CmdControl control;
    assert(CmdControlInit(&control));
    CmdSnapshot snapshot = Ready();
    snapshot.intent.forward = NAN;
    assert(CmdControlUpdate(&control, &snapshot).mode == CMD_STOP && control.safety_result.active == 1u);
    snapshot.intent.forward = 0;
    snapshot.chassis_online = false;
    assert(CmdControlUpdate(&control, &snapshot).mode == CMD_STOP && control.safety_result.active == 4u);
    snapshot.intent.drive = DRIVE_DISABLED;
    CmdDecision decision = CmdControlUpdate(&control, &snapshot);
    assert(decision.mode == CMD_FOLLOW && decision.chassis == CHASSIS_MODE_STOP);
    snapshot.chassis.state = CHASSIS_STATE_LARGE_ANGLE_ABNORMAL;
    assert(CmdControlUpdate(&control, &snapshot).mode == CMD_STOP);
    snapshot.chassis.state = CHASSIS_STATE_NORMAL;
    snapshot.intent.mode = CMD_HOLE;
    snapshot.shoot.friction_speed_low = 1;
    CmdControlUpdate(&control, &snapshot);
    snapshot.shoot.friction_timestamp_ms = 1;
    snapshot.now_ms = 1 + SHOOT_MOTOR_TIMEOUT_MS;
    assert(CmdControlUpdate(&control, &snapshot).posture == GIMBAL_MODE_STAND);
    snapshot.shoot.friction_timestamp_ms = snapshot.now_ms;
    assert(CmdControlUpdate(&control, &snapshot).posture == GIMBAL_MODE_HOLE);
    snapshot.gimbal_online = false;
    assert(CmdControlUpdate(&control, &snapshot).mode == CMD_STOP);
    snapshot.gimbal_online = true;
    assert(CmdControlUpdate(&control, &snapshot).mode == CMD_STOP && control.hole_aborted);
}

static void TestAuthority(void)
{
    CmdControl control;
    CmdReference reference;
    CmdOutput out;
    assert(CmdControlInit(&control) && CmdReferenceInit(&reference));
    CmdSnapshot snapshot = Ready();
    snapshot.intent.fire = true;
    assert(CmdControlUpdate(&control, &snapshot).shoot.fire_mode == FIRE_MODE_OFF_e);
    snapshot.intent.fire = false;
    CmdControlUpdate(&control, &snapshot);
    snapshot.intent.fire = true;
    assert(CmdControlUpdate(&control, &snapshot).shoot.fire_mode == FIRE_MODE_SINGLE_e);
    snapshot.intent.vision = true;
    snapshot.vision_online = true;
    snapshot.vision = (vision_recv_t){.cmd_ID = VISUAL_CMD_RX, .shoot_rate = 1, .yaw = 90};
    CmdDecision decision = CmdControlUpdate(&control, &snapshot);
    assert(decision.vision_requested && !decision.vision_active);
    snapshot.vision.appear = vision_appear_e;
    snapshot.vision.shoot = 1;
    decision = CmdControlUpdate(&control, &snapshot);
    assert(decision.vision_active && decision.shoot.fire_mode == FIRE_MODE_AUTO_e);
    assert(CmdBuild(&reference, &snapshot, &decision, 0.002f, &out));
    assert(fabsf(out.gimbal.yaw_x - DEG_TO_RAD(90)) < 1e-5f);
    snapshot.vision_online = false;
    decision = CmdControlUpdate(&control, &snapshot);
    assert(decision.vision_released && !decision.vision_active && decision.shoot.fire_mode == FIRE_MODE_OFF_e);
    assert(CmdBuild(&reference, &snapshot, &decision, 0.002f, &out));
    assert(fabsf(out.gimbal.yaw_x - snapshot.gimbal.yaw_position) < 1e-5f && out.gimbal.pitch_x == snapshot.gimbal.pitch_position);
    snapshot.vision_online = true;
    assert(CmdControlUpdate(&control, &snapshot).shoot.fire_mode == FIRE_MODE_AUTO_e);
    snapshot.vision.shoot = NAN;
    assert(CmdControlUpdate(&control, &snapshot).shoot.fire_mode == FIRE_MODE_OFF_e);
    snapshot.vision.shoot = 0;
    assert(CmdControlUpdate(&control, &snapshot).shoot.request_released);
    snapshot.vision.shoot = 1;
    assert(CmdControlUpdate(&control, &snapshot).shoot.fire_mode == FIRE_MODE_AUTO_e);
    snapshot.vision.yaw = NAN;
    assert(!CmdControlUpdate(&control, &snapshot).vision_active);
    snapshot.gimbal_online = false;
    snapshot.chassis_online = false;
    decision = CmdControlUpdate(&control, &snapshot);
    assert(decision.mode == CMD_STOP && control.safety_result.active == 6u);
    assert(CmdBuild(&reference, &snapshot, &decision, 0.002f, &out));
    assert(out.gimbal.mode == GIMBAL_MODE_STOP && out.shoot.friction_mode == FRICTION_DISABLED && out.chassis.mode_boost == 0);
}

static void TestManualTrajectory(void)
{
    CmdReference reference;
    CmdOutput out;
    CmdSnapshot snapshot = Ready();
    CmdDecision decision = {.mode = CMD_FOLLOW, .posture = GIMBAL_MODE_STAND, .chassis = CHASSIS_MODE_NORMAL};
    const float dt = 0.002f;
    snapshot.gimbal.yaw_position = 3.14f;
    snapshot.intent.yaw = 1.0f;
    snapshot.intent.pitch = 1.0f;
    assert(CmdReferenceInit(&reference));
    assert(CmdBuild(&reference, &snapshot, &decision, dt, &out));
    assert(out.gimbal.pitch_x == snapshot.gimbal.pitch_position && out.gimbal.yaw_v == 0.0f);
    snapshot.gimbal.yaw_vel = -2.0f;
    snapshot.gimbal.pitch_vel = -2.0f;
    assert(CmdBuild(&reference, &snapshot, &decision, dt, &out));
    assert(fabsf(out.gimbal.yaw_a - yaw_jerk * dt) < 1e-5f && fabsf(out.gimbal.pitch_a - pitch_jerk * dt) < 1e-5f);
    assert(fabsf(out.gimbal.yaw_v - 0.5f * yaw_jerk * dt * dt) < 1e-6f);
    bool wrapped = false;
    for (int step = 0; step < 500; ++step)
    {
        const cmd2gimbal_data_t previous = out.gimbal;
        assert(CmdBuild(&reference, &snapshot, &decision, dt, &out));
        wrapped |= previous.yaw_x - out.gimbal.yaw_x > M_PI;
        assert(fabsf(out.gimbal.yaw_v - previous.yaw_v) <= yaw_acceleration * dt + 1e-5f);
        assert(fabsf(out.gimbal.pitch_v - previous.pitch_v) <= pitch_acceleration * dt + 1e-5f);
        assert(out.gimbal.pitch_x <= PITCH_POS_LIMIT_MAX && out.gimbal.pitch_x >= PITCH_POS_LIMIT_MIN);
        assert(out.gimbal.yaw_x >= -M_PI && out.gimbal.yaw_x < M_PI);
    }
    assert(wrapped && out.gimbal.yaw_v == yaw_speed && out.gimbal.yaw_a == 0.0f);
    assert(fabsf(out.gimbal.pitch_x - PITCH_POS_LIMIT_MAX) < 1e-5f && out.gimbal.pitch_v == 0.0f);
    snapshot.intent.yaw = 0.0f;
    snapshot.intent.pitch = -1.0f;
    for (int step = 0; step < 500; ++step)
        assert(CmdBuild(&reference, &snapshot, &decision, dt, &out));
    assert(fabsf(out.gimbal.pitch_x - PITCH_POS_LIMIT_MIN) < 1e-5f && out.gimbal.pitch_v == 0.0f);
    const float yaw_hold = out.gimbal.yaw_x;
    assert(out.gimbal.yaw_v == 0.0f && out.gimbal.yaw_a == 0.0f);
    decision.mode = CMD_HOLE;
    for (int step = 0; step < 350; ++step)
        assert(CmdBuild(&reference, &snapshot, &decision, dt, &out));
    assert(out.gimbal.pitch_x == 0.0f && out.gimbal.pitch_v == 0.0f && out.gimbal.yaw_x == yaw_hold);
    decision.mode = CMD_FOLLOW;
    assert(CmdBuild(&reference, &snapshot, &decision, dt, &out) && out.gimbal.pitch_v < 0.0f);
    decision.mode = CMD_STOP;
    assert(CmdBuild(&reference, &snapshot, &decision, dt, &out) && !reference.enabled);
    decision.mode = CMD_FOLLOW;
    snapshot.intent.pitch = 0.0f;
    snapshot.gimbal.yaw_position = 0.25f;
    snapshot.gimbal.pitch_position = PITCH_POS_LIMIT_MAX - 0.001f;
    snapshot.gimbal.pitch_vel = 1.0f;
    assert(CmdBuild(&reference, &snapshot, &decision, dt, &out));
    assert(out.gimbal.yaw_x == snapshot.gimbal.yaw_position && out.gimbal.yaw_v == snapshot.gimbal.yaw_vel);
    for (int step = 0; step < 400; ++step)
    {
        assert(CmdBuild(&reference, &snapshot, &decision, dt, &out));
        assert(out.gimbal.pitch_x <= PITCH_POS_LIMIT_MAX && out.gimbal.pitch_x >= PITCH_POS_LIMIT_MIN);
    }
    assert(out.gimbal.pitch_x == 0.0f && out.gimbal.pitch_a == 0.0f);
    assert(!CmdBuild(&reference, &snapshot, &decision, NAN, &out) && !reference.enabled && out.gimbal.mode == GIMBAL_MODE_STOP);
}

static void TestReferenceTransitions(void)
{
    CmdReference reference;
    CmdOutput out;
    CmdSnapshot snapshot = Ready();
    CmdDecision decision = {.mode = CMD_FOLLOW, .posture = GIMBAL_MODE_STAND, .chassis = CHASSIS_MODE_NORMAL};
    const float dt = 0.002f;
    snapshot.gimbal.pitch_position = 0.0f;
    assert(CmdReferenceInit(&reference));
    assert(CmdBuild(&reference, &snapshot, &decision, dt, &out));
    snapshot.gimbal.yaw_vel = -4.0f;
    snapshot.gimbal.pitch_vel = 4.0f;
    snapshot.vision = (vision_recv_t){.yaw = 45.0f, .v_yaw = yaw_speed, .v_pitch_base_relative = -pitch_speed, .a_yaw = 4.0f, .a_pitch_base_relative = -3.0f};
    decision.vision_active = true;
    assert(CmdBuild(&reference, &snapshot, &decision, dt, &out));
    assert(fabsf(out.gimbal.yaw_x - DEG_TO_RAD(45.0f)) < 1e-5f);
    assert(out.gimbal.yaw_v == yaw_acceleration * dt && out.gimbal.pitch_v == -pitch_acceleration * dt);
    assert(out.gimbal.yaw_a == 4.0f && out.gimbal.pitch_a == -3.0f);
    assert(out.chassis.w == chassis_follow_ff * out.gimbal.yaw_v);
    snapshot.vision.v_yaw = -yaw_speed;
    snapshot.vision.v_pitch_base_relative = pitch_speed;
    assert(CmdBuild(&reference, &snapshot, &decision, 0.0f, &out));
    assert(out.gimbal.yaw_v == yaw_acceleration * dt && out.gimbal.pitch_v == -pitch_acceleration * dt);
    assert(CmdBuild(&reference, &snapshot, &decision, 1.0f, &out));
    assert(fabsf(out.gimbal.yaw_v - yaw_acceleration * (dt - GIMBAL_CTRL_DT_MAX_S)) < 1e-5f);
    const cmd2gimbal_data_t last = out.gimbal;
    decision.vision_active = false;
    decision.vision_released = true;
    assert(CmdBuild(&reference, &snapshot, &decision, dt, &out));
    assert(out.gimbal.yaw_v == last.yaw_v && out.gimbal.pitch_v == last.pitch_v);
    assert(out.gimbal.yaw_a == 0.0f && out.gimbal.pitch_a == 0.0f);

    decision.vision_released = false;
    snapshot.intent.yaw = 1.0f;
    snapshot.gimbal.state = GIMBAL_STATE_LYING_e;
    snapshot.gimbal.yaw_motor_position = chassis_gimbal_offset + 0.2f;
    for (int step = 0; step < 30; ++step)
    {
        const float previous = out.gimbal.yaw_v;
        snapshot.gimbal.yaw_position -= 0.002f;
        snapshot.gimbal.yaw_motor_vel = step % 2 == 0 ? 10.0f : -10.0f;
        assert(CmdBuild(&reference, &snapshot, &decision, dt, &out));
        assert(fabsf(out.gimbal.yaw_x - (snapshot.gimbal.yaw_position - 0.2f + YAW_HOLE_LIMIT_MAX)) < 1e-5f);
        assert(fabsf(out.gimbal.yaw_v - previous) <= yaw_acceleration * dt + 1e-5f);
        assert(out.gimbal.yaw_a == 0.0f && out.chassis.w == chassis_follow_ff * reference.yaw.velocity);
    }
    const float edge_rate = out.gimbal.yaw_v;
    snapshot.gimbal.state = GIMBAL_STATE_STAND_e;
    assert(CmdBuild(&reference, &snapshot, &decision, dt, &out));
    assert(fabsf(out.gimbal.yaw_v - edge_rate) <= yaw_acceleration * dt + 1e-5f);
}

static void TestFeederHandshake(void)
{
    CmdControl control;
    ShootGate gate;
    assert(CmdControlInit(&control) && ShootGateInit(&gate));
    CmdSnapshot snapshot = Ready();
    snapshot.shoot.trigger_ready = 0;
    snapshot.intent.fire = true;
    CmdDecision result = CmdControlUpdate(&control, &snapshot);
    assert(!ShootGateUpdate(&gate, &result.shoot) && !gate.ready);
    snapshot.intent.fire = false;
    result = CmdControlUpdate(&control, &snapshot);
    assert(!ShootGateUpdate(&gate, &result.shoot) && gate.ready);
    snapshot.shoot.trigger_ready = 1;
    CmdControlUpdate(&control, &snapshot);
    snapshot.intent.fire = true;
    result = CmdControlUpdate(&control, &snapshot);
    assert(ShootGateUpdate(&gate, &result.shoot));
    assert(!ShootGateUpdate(&gate, &result.shoot));
    snapshot.intent.fire = false;
    CmdControlUpdate(&control, &snapshot);
    snapshot.intent.fire = true;
    result = CmdControlUpdate(&control, &snapshot);
    assert(ShootGateUpdate(&gate, &result.shoot));
    ShootGateReset(&gate, false);
    assert(!ShootGateUpdate(&gate, &result.shoot) && !gate.ready);
    assert(!ShootCommandValid(&result.shoot, SHOOT_CMD_TIMEOUT_MS));
    snapshot.shoot.trigger_ready = 0;
    result = CmdControlUpdate(&control, &snapshot);
    assert(!ShootGateUpdate(&gate, &result.shoot) && !gate.ready);
}

static void TestVisionLevel(void)
{
    CmdControl control;
    ShootGate gate;
    assert(CmdControlInit(&control) && ShootGateInit(&gate));
    CmdSnapshot snapshot = Ready();
    snapshot.intent.vision = true;
    snapshot.vision_online = true;
    snapshot.vision = (vision_recv_t){.cmd_ID = VISUAL_CMD_RX, .appear = vision_appear_e, .shoot = 1, .shoot_rate = 1};
    snapshot.intent.fire_mode = FIRE_MODE_OFF_e;
    snapshot.shoot.trigger_ready = 0;
    CmdDecision result = CmdControlUpdate(&control, &snapshot);
    assert(result.vision_active && !result.shoot.request_released && result.shoot.friction_mode == FRICTION_DISABLED);
    assert(!ShootGateUpdate(&gate, &result.shoot) && !gate.ready);

    snapshot.intent.fire_mode = FIRE_MODE_SINGLE_e;
    result = CmdControlUpdate(&control, &snapshot);
    assert(result.shoot.friction_mode == FRICTION_SPIN && result.shoot.fire_mode == FIRE_MODE_OFF_e);
    assert(!ShootGateUpdate(&gate, &result.shoot) && gate.ready);
    snapshot.shoot.trigger_ready = gate.ready;
    result = CmdControlUpdate(&control, &snapshot);
    assert(result.vision_fire_permitted && result.shoot.fire_mode == FIRE_MODE_AUTO_e && result.shoot.fire_rate == 2);
    assert(ShootGateUpdate(&gate, &result.shoot));
    const uint32_t request = result.shoot.request_id;
    snapshot.vision.shoot_rate = 3;
    result = CmdControlUpdate(&control, &snapshot);
    assert(result.shoot.request_id == request && result.shoot.fire_rate == 6 && ShootGateUpdate(&gate, &result.shoot));
    snapshot.vision.shoot_rate = 0;
    result = CmdControlUpdate(&control, &snapshot);
    assert(!result.vision_fire_permitted && result.shoot.fire_mode == FIRE_MODE_OFF_e && !ShootGateUpdate(&gate, &result.shoot));
    snapshot.vision.shoot_rate = 2;
    result = CmdControlUpdate(&control, &snapshot);
    assert(result.shoot.fire_rate == 4 && ShootGateUpdate(&gate, &result.shoot));

    ShootGateReset(&gate, true);
    assert(!ShootGateUpdate(&gate, &result.shoot) && gate.fault_blocked);
    snapshot.shoot.trigger_ready = 0;
    result = CmdControlUpdate(&control, &snapshot);
    assert(!ShootGateUpdate(&gate, &result.shoot) && !gate.ready);
    snapshot.vision.shoot = NAN;
    result = CmdControlUpdate(&control, &snapshot);
    assert(!ShootGateUpdate(&gate, &result.shoot) && gate.fault_blocked);
    snapshot.vision.shoot = 0.5f;
    result = CmdControlUpdate(&control, &snapshot);
    assert(result.shoot.request_released && !ShootGateUpdate(&gate, &result.shoot) && gate.ready);
    snapshot.shoot.trigger_ready = gate.ready;
    snapshot.vision.shoot = 1;
    result = CmdControlUpdate(&control, &snapshot);
    assert(ShootGateUpdate(&gate, &result.shoot));
    snapshot.intent.fire = true;
    snapshot.vision.appear = vision_not_appear_e;
    result = CmdControlUpdate(&control, &snapshot);
    assert(!result.vision_active && result.shoot.fire_mode == FIRE_MODE_OFF_e && !ShootGateUpdate(&gate, &result.shoot));
}

#if VOFA_SHOOT_DIAG
static void TestVofa(void)
{
    CmdControl control;
    CmdReference reference;
    CmdOutput output;
    assert(CmdControlInit(&control) && CmdReferenceInit(&reference));
    CmdSnapshot snapshot = Ready();
    snapshot.now_ms = 104;
    snapshot.intent.vision = true;
    snapshot.vision_online = true;
    snapshot.vision = (vision_recv_t){.cmd_ID = VISUAL_CMD_RX, .appear = vision_appear_e, .shoot_rate = 2, .shoot_rate_u8 = 7, .yaw = 15};
    snapshot.shoot.execution_flags = 31;
    snapshot.shoot.trigger_speed = -12.5f;
    snapshot.shoot.trigger_current = 1.5f;
    snapshot.shoot.friction_speed = 430;
    const CmdVofaRx rx = {.received_us = 100900, .interval_us = 5000, .frames = 9, .crc_errors = 1, .length_errors = 2, .sbus_online = true};
    const float sbus[16] = {[SBUS_CH_ENABLE] = 1, [SBUS_CH_VISION] = 1, [SBUS_CH_FIRE_MODE] = -0.5f};
    float channels[VOFA_CHANNELS + 1] = {123};
    CmdControlUpdate(&control, &snapshot);
    snapshot.vision.shoot = 1;
    CmdDecision decision = CmdControlUpdate(&control, &snapshot);
    assert(CmdBuild(&reference, &snapshot, &decision, 0.002f, &output));
    CmdVofaPack(channels, sbus, &rx, &snapshot, &control, &decision, &output);
    assert(channels[0] == 123 && channels[1] == 1 && channels[2] == 1 && channels[6] == -0.5f);
    assert(channels[9] == 1 && channels[10] == 7 && channels[11] == 1 && channels[12] == 2 && channels[13] == 15);
    assert(channels[22] == 4 && channels[23] == 5 && channels[24] == 9 && channels[25] == 1 && channels[26] == 2);
    assert((uint32_t)channels[27] == 0x16ffu && (uint32_t)channels[28] == 0x4848u);
    assert(channels[29] == (float)FRICTION_SPIN && channels[30] == (float)FIRE_MODE_AUTO_e && channels[31] == 4 && channels[32] == 1);
    assert(channels[34] == 31 && channels[37] == -12.5f && channels[39] == 1.5f && channels[40] == 430);
    snapshot.vision.shoot = INFINITY;
    snapshot.vision.yaw = NAN;
    decision = CmdControlUpdate(&control, &snapshot);
    assert(CmdBuild(&reference, &snapshot, &decision, 0.002f, &output));
    CmdVofaPack(channels, sbus, &(CmdVofaRx){0}, &snapshot, &control, &decision, &output);
    assert(channels[11] == -999999 && channels[13] == -999999 && channels[22] == -1 && channels[30] == (float)FIRE_MODE_OFF_e);
    assert(isinf(snapshot.vision.shoot) && isnan(snapshot.vision.yaw));
}
#endif

int main(void)
{
    TestInput();
    TestPosture();
    TestPitchdownTorque();
    TestHole();
    TestInterlocks();
    TestAuthority();
    TestManualTrajectory();
    TestReferenceTransitions();
    TestFeederHandshake();
    TestVisionLevel();
#if VOFA_SHOOT_DIAG
    TestVofa();
#endif
    puts("gimbal control replay: PASS");
}
