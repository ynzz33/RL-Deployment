"""独立 D430 短录制。仅输出深度和相机相对时间，不接入控制程序。"""
import argparse
from pathlib import Path
import struct
import time

import numpy as np


def record(pipe, scale, file, count):
    if not np.isfinite(scale) or scale <= 0:
        raise ValueError("invalid Z16 scale")
    file.write(struct.pack("<f", scale))
    start = domain = None
    previous = -1
    last_number = None
    for _ in range(count):
        frames = pipe.wait_for_frames(2000)
        arrival = time.monotonic_ns()
        frame = frames.get_depth_frame()
        if not frame:
            raise RuntimeError("missing depth frame")
        if start is None:
            start = frame.get_timestamp()
            domain = frame.get_frame_timestamp_domain()
        ns = round((frame.get_timestamp() - start) * 1000000)
        if ns <= previous or frame.get_frame_timestamp_domain() != domain:
            raise RuntimeError("camera clock discontinuity")
        data = np.asanyarray(frame.get_data())
        if data.shape != (480, 848) or data.dtype != np.uint16:
            raise ValueError("unexpected depth format")
        number = frame.get_frame_number()
        file.write(struct.pack("<q", ns))
        file.write(data.astype("<u2", copy=False).tobytes())
        print(number, ns, arrival, 0 if last_number is None else number - last_number - 1)
        previous, last_number = ns, number


def main():
    import pyrealsense2 as rs

    p = argparse.ArgumentParser()
    p.add_argument("output", type=Path)
    args = p.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    pipe = rs.pipeline()
    cfg = rs.config()
    serial = "116622071784"
    cfg.enable_device(serial)
    cfg.enable_stream(rs.stream.depth, 848, 480, rs.format.z16, 30)
    profile = pipe.start(cfg)
    try:
        device = profile.get_device()
        if device.get_info(rs.camera_info.serial_number) != serial:
            raise RuntimeError("D430 serial mismatch")
        scale = device.first_depth_sensor().get_depth_scale()
        print(serial, device.get_info(rs.camera_info.firmware_version), scale)
        for _ in range(15):
            pipe.wait_for_frames(2000)
        print("frame relative_device_ns arrival_monotonic_ns missing")
        with args.output.open("xb") as file:
            record(pipe, scale, file, 30)
    finally:
        pipe.stop()


if __name__ == "__main__":
    main()
