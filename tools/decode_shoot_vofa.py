import argparse
import csv
import math
import sys


CHANNELS = """
board_us ch4_enable ch5_vision ch6_mode ch7_fire ch8_drive ch9_fire_mode
cmd_id vision_ms appear shoot_rate_u8 shoot shoot_rate yaw pitch target_yaw target_pitch
v_yaw v_pitch a_yaw a_pitch detect_color rx_age_ms rx_interval_ms rx_count crc_errors length_errors
cmd_flags modes friction_mode fire_mode fire_rate request_id consumed_id execution_flags jam_count
trigger_velocity trigger_speed trigger_ref_a trigger_current_a friction_speed
""".split()

FIELDS = {
    27: """sbus_online enabled gimbal_online chassis_online shoot_online vision_online vision_requested
           vision_active manual_armed vision_fire_permitted trigger_ready request_released visual_control
           sbus_frame_lost sbus_failsafe sbus_signal_lost build_failed""".split(),
    28: "stop_input stop_gimbal stop_chassis cmd_mode:2 posture:3 gimbal_safety:2 chassis_abnormal selected_fire_mode:3 drive:2".split(),
    34: """cmd_valid friction_online trigger_online gate_armed trigger_enabled stuck trigger_state:2
           exec_visual exec_friction_mode:2 exec_fire_mode:3 exec_released start_requested plan_failed jam_blocked fault_blocked""".split(),
}


def decode(source, destination):
    writer = csv.writer(destination)
    writer.writerow(CHANNELS + [field.split(':')[0] for fields in FIELDS.values() for field in fields])
    accepted = 0
    dropped = 0
    for row in csv.reader(source):
        if not row:
            continue
        if row[-1] == '':
            row.pop()
        if len(row) != len(CHANNELS):
            dropped += 1
            continue
        try:
            values = [float(cell) for cell in row]
        except ValueError:
            if accepted:
                dropped += 1
            continue
        if not all(map(math.isfinite, values)) or any(not values[index].is_integer() or not 0 <= values[index] < 2**24 for index in FIELDS):
            dropped += 1
            continue
        for index, fields in FIELDS.items():
            flags = int(values[index])
            for field in fields:
                width = int(field.partition(':')[2] or 1)
                row.append(flags & ((1 << width) - 1))
                flags >>= width
        writer.writerow(row)
        accepted += 1
    if not accepted:
        raise SystemExit('没有有效数据，请导出 JustFloat CH0~CH40 共 41 列，保留原始顺序。')
    print(f'已解码 {accepted} 帧，跳过 {dropped} 行。', file=sys.stderr)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='解码全舵云台发射诊断 CSV，结果输出到标准输出。')
    parser.add_argument('csv')
    args = parser.parse_args()
    with open(args.csv, encoding='utf-8-sig', newline='') as stream:
        decode(stream, sys.stdout)
