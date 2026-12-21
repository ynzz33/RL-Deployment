"""Jetson 仅安装 librealsense2.so.2.59 时独立采集 D430，与 capture.py 文件格式一致。"""
import ctypes as c
from pathlib import Path
import struct
import sys
import time

lib = c.CDLL("librealsense2.so.2.59")
ptr = c.c_void_p
integer = c.c_int


def bind(name, result, *types):
    fn = getattr(lib, "rs2_" + name)
    fn.argtypes = [*types, c.POINTER(ptr)]
    fn.restype = result

    def call(*args):
        error = ptr()
        value = fn(*args, c.byref(error))
        if error:
            lib.rs2_get_error_message.restype = c.c_char_p
            raise RuntimeError(name, lib.rs2_get_error_message(error))
        return value
    return call


def close(name, handle):
    fn = getattr(lib, "rs2_" + name)
    fn.argtypes = [ptr]
    fn.restype = None
    fn(handle)


def capture(pipe, file):
    wait = bind("pipeline_wait_for_frames", ptr, ptr, c.c_uint)
    extract = bind("extract_frame", ptr, ptr, integer)
    timestamp = bind("get_frame_timestamp", c.c_double, ptr)
    domain = bind("get_frame_timestamp_domain", integer, ptr)
    number = bind("get_frame_number", c.c_ulonglong, ptr)
    units = bind("depth_frame_get_units", c.c_float, ptr)
    size = bind("get_frame_data_size", integer, ptr)
    data = bind("get_frame_data", ptr, ptr)
    previous = -1
    for i in range(45):
        frames = wait(pipe, 2000)
        arrival = time.monotonic_ns()
        try:
            frame = extract(frames, 0)
        finally:
            close("release_frame", frames)
        try:
            if i < 15:
                continue
            if i == 15:
                scale = units(frame)
                start = timestamp(frame)
                clock = domain(frame)
                if not 0 < scale < 1:
                    raise ValueError("invalid depth unit")
                file.write(struct.pack("<f", scale))
                print("scale", scale, "domain", clock)
            ns = round((timestamp(frame) - start) * 1000000)
            if ns <= previous or domain(frame) != clock or units(frame) != scale or size(frame) != 848*480*2:
                raise ValueError("invalid frame or timestamp")
            file.write(struct.pack("<q", ns))
            file.write(c.string_at(data(frame), size(frame)))
            print(number(frame), ns, arrival)
            previous = ns
        finally:
            close("release_frame", frame)


def with_camera(consume):
    version = bind("get_api_version", integer)()
    ctx = bind("create_context", ptr, integer)(version)
    pipe = bind("create_pipeline", ptr, ptr)(ctx)
    cfg = bind("create_config", ptr)()
    try:
        bind("config_enable_device", None, ptr, c.c_char_p)(cfg, b"116622071784")
        # RS2_STREAM_DEPTH = 1, RS2_FORMAT_Z16 = 1
        bind("config_enable_stream", None, ptr, *([integer]*6))(cfg, 1, -1, 848, 480, 1, 30)
        profile = bind("pipeline_start_with_config", ptr, ptr, ptr)(pipe, cfg)
        try:
            consume(pipe)
        finally:
            bind("pipeline_stop", None, ptr)(pipe)
            close("delete_pipeline_profile", profile)
    finally:
        close("delete_config", cfg)
        close("delete_pipeline", pipe)
        close("delete_context", ctx)


def main(path):
    def write(pipe):
        with path.open("xb") as file:
            capture(pipe, file)
    with_camera(write)


if __name__ == "__main__":
    main(Path(sys.argv[1]))
