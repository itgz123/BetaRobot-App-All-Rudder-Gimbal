# 云台单轴调参

只使用普通 `DAPlink - Launch`。在 `app_parameter.h` 里设置 `PITCHUP_AXIS_STAGE` 和 `YAW_AXIS_STAGE`。两轴独立运行；单轴调试时，调试轴选 02、03、06–17 中的一个阶段，另一轴选 `AXIS_LITE_STAGE_FEEDBACK_CHECK`。两轴都选 `FEEDBACK_CHECK` 时仅这两轴给零；都选 `NORMAL` 时恢复外部指令跟踪。阶段表见主仓 `lib/lib_axis_lite/README.md`。

**下 Pitch 独立控制，调试时也会动作。** 不使用 Axis，App 直接按 `GIMBAL_PITCHDOWN_GRAVITY × cos(下连杆世界角)` 补偿重力，叠加起落速度纠偏和到顶偏置后限幅到 ±10 Nm。跟随或陀螺档请求立起；过洞档仍需摩擦轮低速反馈及 Yaw 对正许可。倒下到位或软件失能后卸力。

## 本轮：上 Pitch 串级验证（07）

这台云台已有一组串级参数：`PITCHUP_TEST_BASE_PID.enabled = false` 表示不覆盖正式 PID，不是关闭闭环。07 使用位置 P=30、速度 PI=1/2、积分限幅 0.25 Nm 和原变速积分。只补粗重力，不提前加摩擦或惯量。未知云台仍从 06 的临时速度环开始，不要照搬本车增益。

上 Pitch 从接近水平处开始，向上留出超过 0.2 rad 行程。使能后等 5 s，执行两次往返，约 10.54 s 完成。记录到 `DONE` 再失能；若出现持续放大的振荡，立即失能。用 `scripts/main.py` 选 07 比较 `I4/I1` 的位置跟踪、`I5/I2` 的轨迹速度跟踪和停留误差。07 通过后，仍需用 06 或 08 单独确认无位置纠偏时有双向匀速段，再拟合重力。

## 03：上 Pitch 粗重力

上 Pitch 选 `AXIS_LITE_STAGE_GRAVITY_COARSE`，Yaw 选 `AXIS_LITE_STAGE_FEEDBACK_CHECK`。**软件使能首拍立即输出** `PITCHUP_AXIS_GRAVITY × cos(I1 − PITCHUP_GRAVITY_OFFSET) + PITCHUP_GRAVITY_BIAS`，当前为 `0.52 × cos(I1)` Nm。只补重力，不保持位置，无等待、不定时结束。软件失能给零。

为下 Pitch 留出完整起落空间，待其到位后再测上 Pitch；支撑上 Pitch，防止未平衡或失能时坠落。慢速换角度，观察 `I2` 的漂移方向，先粗调 `PITCHUP_AXIS_GRAVITY`。上 Pitch 越过位置限幅时，03 仍保持运行，按实测世界角 `I1` 补重力。沿用原有反馈有效性和掉线检查，不按原始电机速度停机。`I7` 是重力补偿，本车减速比为 1 且陷波关闭，未饱和时 `I13` 应与 `I7` 一致，`I14` 始终为零。

## 02：上 Pitch 力矩方向复查

上 Pitch 反馈方向已知，直接选 `AXIS_LITE_STAGE_TORQUE_CHECK`。Yaw 选 `AXIS_LITE_STAGE_FEEDBACK_CHECK`，Yaw 给零力矩。下 Pitch 仍执行遥控姿态命令。

确认下 Pitch 已到位，支撑并卸载上 Pitch，给上 Pitch 留出少量双向行程。使能等待 5 秒后，上 Pitch 仅注入一次 `pulse_first`，持续 `pulse_width` 秒，不叠加重力或闭环，随后回零。只对最终电机指令做力矩限幅。用 I14 和 I13 定位脉冲，结合 I3 力矩反馈，比较 I2 世界角速度、I16 电机速度相对脉冲前趋势的变化。正向应使抬头方向的速度增加，不要求克服重力抬起。响应不明显时不要据此反向；确认方向相反后只将 `PITCHUP_TORQUE_DIRECTION` 改成 `LIB_MOTOR_DIRECTION_REVERSE`，复测，不改已确认的反馈方向。

## 操作

1. 先标定 IMU。折叠机构建议先做上 Pitch 01–03，再做下 Pitch 基本控制，回到正常装车姿态完成上 Pitch，最后 Yaw。03 后直接调 06 临时速度环；09 辨识摩擦，10 辨识惯量。04、05 停用，保留原录波编号。已确认反馈方向时可跳过 01。
2. 固定底盘，为两级 Pitch 留出运动空间，确保能物理断电。不要锁死下 Pitch 后使能。Yaw 实验前建议先将下 Pitch 立起；上 Pitch 实验应在机械行程内留出制动余量。调试期间 Yaw 可能不跟踪外部参考，过洞前须确认已对正。
3. 在 `app_parameter.h` 里按轴检查 `PITCHUP_TEST_CONFIG` 或 `YAW_TEST_CONFIG`，后文 `*` 代表对应轴前缀。两组数值独立，**不是装车辨识结果**。使用重力前馈前必须核对负载、方向、最终电机力矩上限 和支撑，饱和数据不能用于拟合。每次更换轴都要重新核对注入量、总力矩、可用行程、规划速度和波形时长。CAN 年龄只用于离线检查，不是实验停机阈值。
4. 普通 Launch 编译并下载，继续运行。DM 三轴保持协议使能；软件失能发零并复位。**调试不屏蔽底盘、发射、视觉或遥控器指令**。实验轴使用内部激励，`NORMAL` 轴照常跟踪外部参考。只有定时实验等待本轴 `*_AXIS_DELAY_MS`（当前均为 5 秒）。**上电或通信恢复时若总开关已使能，下 Pitch 可能立即起落，调试轴除 01、02 外也可能立即出力**，下载和排障前请先关闭总使能。
5. `FEEDBACK_CHECK` 不占用激励名额，01 始终给零。上 Pitch 超出 `PITCH_POS_LIMIT_MIN/MAX` 时，02 暂停脉冲给零，03 继续补重力，06–17 暂停闭环和激励、只补重力。触限不重置使能等待；**回到允许范围时若等待已满，当拍即可出力**，已开始的实验从原进度继续。Yaw 不再根据下 Pitch 位置中止。零力矩不会防止机构坠落，仍需机械支撑。
6. 06–12 仅在 `*_TEST_BASE_PID.enabled` 为真时使用临时增益，否则沿用正式 PID。两轴模型分别配置 `*_AXIS_GRAVITY`、`*_GRAVITY_OFFSET`、`*_GRAVITY_BIAS`、`*_AXIS_INERTIA`、`*_AXIS_FRICTION` 和 `*_NOTCH`。摩擦默认关闭；09 后在对应宏中填入 `AxisLiteParams_s` 的摩擦字段，选择 `AXIS_FRICTION_LINEAR` 或 `AXIS_FRICTION_TANH`，后者需要正过渡带。位置实验可用本轴 `*_TEST_USE_LQR` 选择已离线验证的 `*_TEST_LQR` 配置，`gain` 第三项非零时，`integral_limit` 决定积分上限。

## VOFA+

UART10，921600，8N1，JustFloat，20 列。`VOFA_GIMBAL_AXIS` 非零且只有一轴激励时自动记录该轴，其余情况按配置选轴；两轴全为 `FEEDBACK_CHECK` 或全为 `NORMAL` 时按该值选轴。不要与 IMU 标定或发射诊断同时启用。保留每次上电的原始 CSV，记录载荷、安装姿态、实验配置和限幅。普通版仍用原 `0xA1` 协议；新实验协议使用 `0xB` 高四位，旧版 Python 工具不解析新协议。

| 列 | 实验含义 |
| --- | --- |
| I0 | VOFA 发送时间 µs，不是电机采样时间 |
| I1–3 | 观测轴世界角、速度、力矩反馈 |
| I4–6 | 内部参考位置、速度、加速度 |
| I7–9 | 重力、惯量、摩擦前馈 Nm |
| I10–11 | 闭环反馈分量 Nm、当前档号（从 0 开始） |
| I12–14 | 限幅前请求、限幅后命令、内部力矩注入 Nm |
| I15–17 | 电机原始位置、速度、反馈年龄 µs（−1 无时间戳） |
| I18 | 发送序号，模 2²⁴；无线缺帧不等于 CAN 掉线 |
| I19 | 23–20 位 `0xB`；19–18 轴号，17–13 Stage，12–10 实验状态，9–7 姿态，6–5 安全状态，4–3 控制模式，2 饱和，1 样本有效，0 观测电机使能 |

实验状态 0 空闲、1 等待、2 运行、3 完成、4 旧录波中止、5 触限暂停；轴号 1 上 Pitch、2 Yaw。只在状态 2、样本有效、反馈正常的区间分析激励，不跨状态 5 拼接数据，分开记录饱和段。I13 不是实际力矩；CAN 反馈年龄不是执行器延迟。
