#!/usr/bin/env python3
"""IMU 安装标定：从 VOFA CSV 处理 IMU 相对云台基座的安装姿态 + 陀螺零偏。

数据来源：app_gimbal.c 的 VOFA 块（三轴零力矩阶段，CH1~CH25），用到的列：
    I0    = DWT 时间戳 (us)
    I2    = euler.pitch (rad)          —— 安装 pitch 读数（KF）
    I4~6  = 陀螺 x/y/z (rad/s)         —— 机体系
    I7~9  = 加速度 x/y/z (m/s²)        —— 比力
    I11   = yaw 编码器位置 (rad)       —— 云台相对底盘（对正 ≈ 1.762）
    I12   = yaw 编码器速度 (rad/s)     —— 逆时针为正

操作流程（固件已保证三轴零力矩，可手动转）：
    1) 静置一段（几秒~几十秒）—— 测陀螺零偏、加速度方向
    2) 俯视逆时针匀速转 yaw 轴若干圈 —— 基座角速度只有 (0, 0, +ω)
    3) 再静置一段

原理：
    · 比力 f = g·R_ib·e_z（R_ib：基座→IMU），静止时 acc/|acc| 就是"基座 z 轴在 IMU 系的方向"；
    · 纯 yaw 转动时 ω_imu = R_ib·(0,0,ω_yaw) = ω_yaw·R_ib[:,2]，与上面同一个方向；
    · 两者一致 ⇒ 数据可用、IMU 与 yaw 轴同源；夹角大说明段选错或有别的轴在动。
    · 安装角按 robot_def.h 的机械结构（IMU x 沿基座 y、y 在 -xoz、z 在 xoz 平面）取
      θ = atan2(u_y, u_z)，u 为基座 z 在 IMU 系的方向。

用法：
    python imu_mount_calib.py <vofa.csv> [--rot-speed 0.3] [--static-speed 0.05]

依赖：pandas、numpy。
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np
import pandas as pd

# 列索引（I0 = 时间戳，I1 = CH1）
COL_TS = "I0"
COL_EULER_PITCH = "I2"
COL_GYRO = ("I4", "I5", "I6")
COL_ACC = ("I7", "I8", "I9")
COL_YAW_POS = "I11"
COL_YAW_SPD = "I12"


def load(path: Path) -> pd.DataFrame:
    if not path.is_file():
        sys.exit(f"[错误] 文件不存在: {path}")
    df = pd.read_csv(path)
    need = [COL_TS, COL_EULER_PITCH, *COL_GYRO, *COL_ACC, COL_YAW_POS, COL_YAW_SPD]
    missing = [c for c in need if c not in df.columns]
    if missing:
        sys.exit(f"[错误] CSV 缺少列 {missing}（应为 VOFA JustFloat 导出，表头 I0,I1,...）")
    return df


def unit(v: np.ndarray) -> np.ndarray:
    n = float(np.linalg.norm(v))
    return v / n if n > 1e-12 else np.zeros_like(v)


def angle_deg(a: np.ndarray, b: np.ndarray) -> float:
    return float(np.degrees(np.arccos(np.clip(np.dot(unit(a), unit(b)), -1.0, 1.0))))


def main() -> None:
    ap = argparse.ArgumentParser(description="IMU 安装标定（VOFA CSV）")
    ap.add_argument("csv", type=Path)
    ap.add_argument("--rot-speed", type=float, default=0.3, help="判定旋转段的 |yaw 速度| 下限 (rad/s)")
    ap.add_argument("--static-speed", type=float, default=0.05, help="判定静止段的 |yaw 速度| 上限 (rad/s)")
    args = ap.parse_args()

    df = load(args.csv)
    t_us = df[COL_TS].to_numpy(dtype=np.float64)
    # 时间戳 32 位 µs 回绕/复位：只在正间隔上累计，用于时长展示
    dt = np.diff(t_us)
    good = dt[(dt > 0) & (dt < 1e6)]
    fs = 1e6 / float(np.median(good)) if good.size else float("nan")

    gyro = df[list(COL_GYRO)].to_numpy(dtype=np.float64)
    acc = df[list(COL_ACC)].to_numpy(dtype=np.float64)
    euler_pitch = df[COL_EULER_PITCH].to_numpy(dtype=np.float64)
    yaw_spd = df[COL_YAW_SPD].to_numpy(dtype=np.float64)
    yaw_pos = df[COL_YAW_POS].to_numpy(dtype=np.float64)

    static = np.abs(yaw_spd) < args.static_speed
    rotating = np.abs(yaw_spd) > args.rot_speed

    print(f"文件     : {args.csv}")
    print(f"样本数   : {len(df)}    约 {fs:.1f} Hz")
    print(f"总时长   : {len(df) / fs:.2f} s" if np.isfinite(fs) else "")
    print(f"静止样本 : {int(static.sum())}    旋转样本 : {int(rotating.sum())}")
    if static.sum() < 10:
        sys.exit("[错误] 静止样本太少：确认开头/结尾确实静置，或调大 --static-speed")
    if rotating.sum() < 10:
        sys.exit("[错误] 旋转样本太少：确认 yaw 轴转过且速度超过 --rot-speed")

    # 为让陀螺零偏只用"开头那段"静置（结尾段可能已发热/漂移），取最早的连续静止段
    idx = np.flatnonzero(static)
    first_run = [idx[0]]
    for k in idx[1:]:
        if k == first_run[-1] + 1:
            first_run.append(k)
        else:
            break
    first_run = np.array(first_run)
    head = first_run[: max(10, min(len(first_run), int(2 * fs)))] if first_run.size else idx

    bias = gyro[head].mean(axis=0)
    acc_static = acc[head].mean(axis=0)
    pitch_static = euler_pitch[head].mean()

    print("\n===== 1. 陀螺零偏（开头静置段均值）=====")
    print(f"  bias = {{{bias[0]:.6f}f, {bias[1]:.6f}f, {bias[2]:.6f}f}}   # rad/s")
    print(f"  角度 = ({np.degrees(bias[0]):+.4f}, {np.degrees(bias[1]):+.4f}, {np.degrees(bias[2]):+.4f}) °/s")
    print("  → 填进 app_gimbal.c 的 s_bmi088_calib.gyro.bias")

    print("\n===== 2. 静止段：重力/比力方向（= 基座 z 轴在 IMU 系的方向）=====")
    up_acc = unit(acc_static)
    print(f"  acc   = ({acc_static[0]:+.4f}, {acc_static[1]:+.4f}, {acc_static[2]:+.4f}) m/s²   |acc| = {np.linalg.norm(acc_static):.4f}")
    print(f"  up_imu= ({up_acc[0]:+.4f}, {up_acc[1]:+.4f}, {up_acc[2]:+.4f})")
    print(f"  与 IMU +z 轴夹角 = {np.degrees(np.arccos(np.clip(up_acc[2], -1, 1))):.2f}°")
    print("  → 哪个分量最接近 ±1，就是基座 z 轴对应的 IMU 轴（判断是否侧装/倒装）")

    print("\n===== 3. 旋转段：纯 yaw 转动给出的同一方向 =====")
    w = gyro[rotating]
    wz = yaw_spd[rotating]
    # 逐样本 ω_imu / ω_yaw 再按 |ω_yaw| 加权平均（只用足够快的样本，避免低速噪声）
    mask = np.abs(wz) > args.rot_speed
    dirs = w[mask] / wz[mask, None]
    axis_rot = unit(np.average(dirs, axis=0, weights=np.abs(wz[mask])))
    print(f"  平均 |ω_yaw| = {np.abs(wz).mean():.3f} rad/s")
    print(f"  axis_imu= ({axis_rot[0]:+.4f}, {axis_rot[1]:+.4f}, {axis_rot[2]:+.4f})")
    print(f"  与静止段 up_imu 夹角 = {angle_deg(axis_rot, up_acc):.2f}°   （应接近 0）")
    print(f"  yaw 编码器转角 = {np.degrees(np.ptp(yaw_pos[rotating])):.1f}°（仅作旋转是否发生的参考）")

    print("\n===== 4. 安装矩阵（IMU→基座）=====")
    theta = np.arctan2(axis_rot[1], axis_rot[2])
    c, s_ = np.cos(theta), np.sin(theta)
    print(f"  结构 = 绕基座 z 90° + 绕 pitch 轴 θ，θ = {np.degrees(theta):+.2f}°（残差 |u_x| = {np.degrees(abs(axis_rot[0])):.2f}°）")
    print("  → robot_def.h（IMU 各轴在基座系的方向，lib_imu_transform 口径）:")
    print(f"    #define GIMBAL_IMU_AXIS_X {{0.0f, 1.0f, 0.0f}}")
    print(f"    #define GIMBAL_IMU_AXIS_Y {{{-c:.5f}f, 0.0f, {s_:.5f}f}}")
    print(f"    #define GIMBAL_IMU_AXIS_Z {{{s_:.5f}f, 0.0f, {c:.5f}f}}")
    print(f"  基座 z 与 acc 世界竖直夹角 = {angle_deg(axis_rot, up_acc):.2f}°（基座相对水平的倾角，含 acc 误差）")


if __name__ == "__main__":
    main()
