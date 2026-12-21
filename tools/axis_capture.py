import argparse
import json
import math
from pathlib import Path
import struct
import time

import numpy as np

from axis_report import report


PAYLOAD = struct.Struct("<20f")
TAIL = b"\x00\x00\x80\x7f"


def decode(data):
    frames = []
    offset = 0
    while True:
        end = data.find(TAIL, offset + PAYLOAD.size)
        if end == -1:
            break
        frame = PAYLOAD.unpack_from(data, end - PAYLOAD.size)
        flags = frame[19]
        if flags.is_integer() and int(flags) >> 16 == 0xA1 and all(map(math.isfinite, frame)):
            frames.append(frame)
            offset = end + len(TAIL)
        else:
            offset = end - PAYLOAD.size + 1
    if len(frames) < 2:
        raise ValueError("未收到足够的 axis-lite v1 帧，请检查串口、固件和 VOFA 通道配置")
    return np.asarray(frames)


def capture(port, seconds):
    import serial

    data = bytearray()
    device = serial.Serial(port=None, baudrate=921600, timeout=0.05, exclusive=True)
    device.dtr = device.rts = False
    device.port = port
    with device:
        device.reset_input_buffer()
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            data.extend(device.read(2048))
    return data


def main():
    parser = argparse.ArgumentParser(description="只读采集 axis-lite v1 JustFloat，运行前关闭 VOFA+ 串口")
    parser.add_argument("port")
    parser.add_argument("output", type=Path)
    parser.add_argument("--seconds", type=float, default=30)
    args = parser.parse_args()
    if not 0 < args.seconds <= 600 or args.output.exists():
        parser.error("采集时长应在 (0, 600] 秒内，输出文件不能已存在")
    try:
        data = capture(args.port, args.seconds)
        rows = decode(data)
        result = report(rows)
        result["unparsed_bytes_including_edges"] = len(data) - len(rows) * (PAYLOAD.size + len(TAIL))
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open("x", encoding="utf-8") as stream:
            np.savetxt(stream, rows, fmt="%.9g", delimiter=",", header=",".join(f"I{index}" for index in range(20)), comments="")
    except (OSError, ValueError, ImportError) as error:
        parser.error(str(error))
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
