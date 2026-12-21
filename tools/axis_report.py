import argparse
import csv
import json

import numpy as np


AXES = {1: "pitchup", 2: "yaw", 3: "pitchdown"}


def load(stream):
    if next(csv.reader(stream), []) != [f"I{index}" for index in range(20)]:
        raise ValueError("需要 VOFA+ JustFloat 原始列 I0..I19")
    rows = np.loadtxt(stream, delimiter=",", ndmin=2)
    if rows.shape[1] != 20 or len(rows) < 2 or not np.isfinite(rows).all():
        raise ValueError("至少需要两帧完整、有限的采样数据")
    return rows


def metrics(values):
    magnitude = np.abs(values)
    return dict(rms=float(np.sqrt(np.mean(values**2))), mae=float(magnitude.mean()),
                p95=float(np.percentile(magnitude, 95)), peak=float(magnitude.max()))


def report(rows, require_passive=False, require_zero=False):
    if not np.all((rows[:, 18:] >= 0) & (rows[:, 18:] < 2**24) & (rows[:, 18:] == np.floor(rows[:, 18:]))):
        raise ValueError("序号或状态字无效")
    sequence, flags = rows[:, 18:].astype(np.int64).T
    axis = int((flags[0] >> 12) & 3)
    if axis not in AXES or np.any(flags >> 16 != 0xA1) or np.any(flags >> 11 != flags[0] >> 11):
        raise ValueError("不是同一轴、同一采集模式的 axis-lite v1 日志，请勿混用旧协议")
    passive = bool(flags[0] & 0x800)
    zero = bool(flags[0] & 0x4000)
    if (passive and zero) or flags[0] & 0x8000:
        raise ValueError("采集模式标记无效")
    if require_zero and not zero:
        raise ValueError("需要三轴使能零力矩固件，旧失能日志不能当作零力矩基线")
    if require_passive and not passive:
        raise ValueError("不是失能采集固件")
    if passive and (np.any(flags & 0x70F) or np.any(rows[:, 12:15])):
        raise ValueError("失能采集出现非零控制状态或指令，停止测试并检查固件")
    if zero and (np.any(flags & 0x70F) or np.any(rows[:, 7:10]) or np.any(rows[:, 12:15])):
        raise ValueError("零力矩采集中出现非零指令或闭环状态，请停止测试")
    time = rows[:, 0]
    intervals = np.diff(time)
    steps = np.diff(sequence) % 2**24
    if np.any(intervals <= 0) or np.any(steps == 0) or np.any(steps >= 2**23):
        raise ValueError("时间或序号重复/倒退，请按单次上电分段导出")
    age = rows[:, 17]
    safety = (flags >> 4) & 15
    mode = (flags >> 2) & 3
    valid = (flags & 1) != 0
    position = np.unwrap(rows[:, 1]) if axis == 2 else rows[:, 1]
    result = dict(axis=AXES[axis], passive=passive, zero_torque=zero, frames=len(rows), seconds=float((time[-1] - time[0]) * 1e-6),
                  missing_frames=int(np.sum(steps - 1)), period_median_us=float(np.median(intervals / steps)),
                  interval_max_us=float(intervals.max()), safety_frames=int(np.count_nonzero(safety)),
                  no_feedback_frames=int(np.count_nonzero(age < 0)), active_frames=int(valid.sum()))
    gaps = np.flatnonzero(steps > 1) + 1
    result["missing_percent"] = 100 * result["missing_frames"] / (result["missing_frames"] + len(rows))
    result["gap_count"] = int(gaps.size)
    result["longest_run_frames"] = int(np.diff(np.r_[0, gaps, len(rows)]).max())
    if np.any(steps == 1):
        result["consecutive_interval_std_us"] = float(intervals[steps == 1].std())
    if np.any(age >= 0):
        result["feedback_age_us"] = metrics(age[age >= 0])
    if zero:
        states = rows[:, 4:7]
        status = rows[:, 10]
        ready = ((status == 1) & np.all(states == 1, axis=1) & (safety == 0) & (age >= 0) & (age < 10000)
                 & (rows[:, 11] >= 0) & (rows[:, 11] < 10000))
        result["dm_states"] = {name: np.unique(states[:, index]).tolist() for index, name in enumerate(AXES.values())}
        result["zero_status"] = np.unique(status).tolist()
        result["ready_frames"] = int(ready.sum())
        if not ready.all():
            if require_zero:
                raise ValueError(f"只有 {ready.sum()}/{len(rows)} 帧满足三轴使能且反馈正常，检查 I4–I6、I10–I11 和 I19")
            return result
        result["measured_nm"] = metrics(rows[:, 3])
        result["speed_bins"] = []
        for lower, upper in ((0.1, 0.5), (0.5, 1), (1, 2), (2, 3), (3, 4), (4, 6)):
            moving = (np.abs(rows[:, 16]) >= lower) & (np.abs(rows[:, 16]) < upper)
            if moving.any():
                opposing = -np.sign(rows[moving, 16]) * rows[moving, 3]
                result["speed_bins"].append(dict(rad_s=[lower, upper], frames=int(moving.sum()),
                                                 median_opposing_feedback_nm=float(np.median(opposing))))
    if not valid.any():
        result["position_span_rad"] = float(np.ptp(position))
        result["position_std_rad"] = float(position.std())
        result["speed_std_rad_s"] = float(rows[:, 2].std())
        result["speed_rad_s"] = metrics(rows[:, 2])
        result["speed_mean_rad_s"] = float(np.mean(rows[:, 2]))
        result["raw_speed_rad_s"] = metrics(rows[:, 16])
        if np.all(age >= 0) and np.all(steps == 1) and intervals.max() < 2 * np.median(intervals):
            encoder = np.unwrap(rows[:, 15])
            result["encoder_span_rad"] = float(np.ptp(encoder))
            result["encoder_delta_rad"] = float(encoder[-1] - encoder[0])
            result["raw_speed_integral_rad"] = float(np.dot(intervals * 0.5e-6, rows[:-1, 16] + rows[1:, 16]))
            if len(rows) >= 256:
                speed = rows[:, 2] - rows[:, 2].mean()
                power = np.abs(np.fft.rfft(speed * np.hanning(len(speed)))) ** 2
                if power[1:].max() > 0:
                    freq = np.fft.rfftfreq(len(speed), np.mean(intervals) * 1e-6)
                    result["speed_spectrum_peak_hz"] = float(freq[1 + power[1:].argmax()])
        return result
    usable = valid & (safety == 0) & (age >= 0) & (age < 100000)
    for control, label in ((1, "torque"), (2, "velocity"), (3, "position")):
        mask = usable & (mode == control)
        if not mask.any():
            continue
        stats = dict(frames=int(mask.sum()), saturation_ratio=float(np.mean((flags[mask] & 2) != 0)),
                     command_nm=metrics(rows[mask, 13]), measured_nm=metrics(rows[mask, 3]))
        if control == 3:
            error = rows[mask, 4] - rows[mask, 1]
            if axis == 2:
                error = (error + np.pi) % (2 * np.pi) - np.pi
            stats["error_rad"] = metrics(error)
        if control >= 2:
            stats["error_rad_s"] = metrics(rows[mask, 5] - rows[mask, 2])
        result[label] = stats
    return result


def main():
    parser = argparse.ArgumentParser(description="axis-lite v1 VOFA 日志检查与分模式量化")
    parser.add_argument("csv")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--passive", action="store_true", help="仅检查旧版失能日志")
    mode.add_argument("--zero", action="store_true", help="要求全程三轴使能、零指令和新鲜反馈")
    args = parser.parse_args()
    try:
        with open(args.csv, encoding="utf-8-sig", newline="") as stream:
            result = report(load(stream), args.passive, args.zero)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
