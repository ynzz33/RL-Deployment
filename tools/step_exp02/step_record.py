"""只读跟随 Step 待定和 Step 请求，保留切模前后的同一段深度记录。"""
import argparse
from collections import deque
import json
import math
import os
from pathlib import Path
import shutil
import signal
import struct
import time

import numpy as np

ROWS = (np.arange(27) * 2 + 1) * 480 // 54
COLS = (np.arange(48) * 2 + 1) * 848 // 96


def preprocess(raw, scale):
    z = np.frombuffer(raw, "<u2").reshape(480, 848)[np.ix_(ROWS, COLS)] * np.float32(scale)
    z[:, COLS < 59] = 0
    return np.where((z >= .25) & (z <= 2.5), (z - .25) / 2.25, 0).astype("<f4")


class Recorder:
    def __init__(self, root, standby_column=False):
        self.root = root
        self.standby_index = -1 if standby_column else None
        self.frames = deque()
        self.active = None
        self.last = None
        self.seq = None
        self.watermark = 0
        self.files = []

    def push(self, arrival, number, stamp, domain, scale, raw):
        if self.active is None and len(self.frames) >= 60:
            self.frames.popleft()
        if len(self.frames) >= 60 or arrival <= self.watermark:
            raise RuntimeError("depth backlog or invalid clock")
        self.frames.append((arrival, number, stamp, domain, scale, raw))

    def begin(self, ns):
        folder = self.root / ("step-" + str(ns))
        folder.mkdir(mode=0o750, parents=True)
        self.active = ns
        self.last = None
        self.first = None
        self.count = 0
        self.missing = 0
        self.first_step_request = None
        self.scale = None
        for name, mode in (("depth.bin", "xb"), ("input.f32", "xb"), ("frames.csv", "x"), ("requests.csv", "x")):
            self.files.append((folder / name).open(mode))
        self.raw, self.inputs, self.index, self.requests = self.files
        self.index.write("index,frame,device_ms,domain,arrival_ns,missing,positive_pixels\n")
        self.requests.write("request_ns,log_sequence,latest_frame,arrival_age_ms,requested_profile,step_standby\n")
        print("STEP_BEGIN", ns, flush=True)

    def stop(self, ns, reason):
        if self.active is None:
            return
        for f in self.files:
            f.close()
        self.files.clear()
        summary = dict(start_ns=self.active, end_ns=ns, reason=reason,
                       frames=self.count, missing=self.missing, scale=self.scale,
                       serial="116622071784", first_step_request_ns=self.first_step_request,
                       source="control.csv request timeline; latest_frame by arrival, not verified model input")
        (self.root / ("step-" + str(self.active)) / "summary.json").write_text(json.dumps(summary))
        print("STEP_END", summary, flush=True)
        self.active = None

    def save(self, frame):
        ns, number, stamp, domain, scale, raw = frame
        if self.count % 30 == 0 and shutil.disk_usage(self.root).free < 5 * 1024**3:
            raise RuntimeError("less than 5 GiB free")
        if self.first is None:
            self.first, self.scale = ns, scale
            self.raw.write(struct.pack("<f", scale))
        if scale != self.scale or (self.last and number <= self.last[0]):
            raise RuntimeError("D430 reset during Step")
        missing = number - self.last[0] - 1 if self.last else 0
        self.missing += missing
        data = preprocess(raw, scale)
        self.raw.write(struct.pack("<q", ns - self.first))
        self.raw.write(raw)
        self.inputs.write(data.tobytes())
        self.index.write(f"{self.count},{number},{stamp},{domain},{ns},{missing},{np.count_nonzero(data)}\n")
        self.count += 1
        self.last = number, ns

    def row(self, line):
        parts = line.split(b",")
        ns, mode, req, seq, dropped = (int(parts[i]) for i in (0, 1, 31, 100, 101))
        standby = self.standby_index is not None and parts[self.standby_index].strip() == b"1"
        if ns <= self.watermark or dropped or (self.seq is not None and seq != self.seq + 1):
            raise RuntimeError("control log gap")
        if self.active is not None and ns - self.watermark > 50000000:
            self.stop(self.watermark + 1000000, "rl_exit")
        self.watermark, self.seq = ns, seq
        # 等到日志时间越过到帧时间才落盘，避免批量刷新造成退出后多录。
        while self.frames and self.frames[0][0] < ns:
            frame = self.frames.popleft()
            if self.active is not None:
                self.save(frame)
        record = mode == 2 and (req == 3 or (standby and req == 0))
        if self.active is not None and (mode != 2 or (req != -1 and not record)):
            self.stop(ns, "exit")
        if record:
            if self.active is None:
                self.begin(ns)
            if req == 3 and self.first_step_request is None:
                self.first_step_request = ns
            number, age = (self.last[0], (ns - self.last[1]) / 1e6) if self.last else ("", "")
            self.requests.write(f"{ns},{seq},{number},{age},{req},{int(standby)}\n")


def mapped_capture(ns, stamp, domain):
    # GLOBAL_TIME 毫秒映射到单调钟。用前后两次单调钟读数的中点减小采样误差。
    if domain != 2 or not math.isfinite(stamp) or not 0 < stamp < 2**63 / 1_000_000:
        return None
    before = time.monotonic_ns()
    wall = time.time_ns()
    after = time.monotonic_ns()
    capture = round(stamp * 1_000_000) + (before + after) // 2 - wall
    if capture <= 0 or capture > ns or ns - capture > 100_000_000:
        return None
    return capture


def write_packet(path, ns, number, capture, scale, raw):
    tmp = path.with_suffix(f".{os.getpid()}.partial")
    with tmp.open("xb") as f:
        os.fchmod(f.fileno(), 0o600)
        f.write(struct.pack("<QqQq", 0x4443343330455832, ns, number, capture))
        f.write(preprocess(raw, scale).tobytes())
    os.replace(tmp, path)


def publish(path, ns, number, stamp, domain, scale, raw):
    # 单帧离线对照仍严格拒绝坏时间戳。
    capture = mapped_capture(ns, stamp, domain)
    if capture is None:
        raise RuntimeError("invalid D430 clock mapping")
    write_packet(path, ns, number, capture, scale, raw)


class LivePublisher:
    """时钟失配只隔离坏帧，保留最后有效包的原时间，禁止给旧帧续期。"""

    def __init__(self, path):
        self.path = path
        self.last = None
        self.pending = None
        self.dropped = 0
        self.good = 0

    def push(self, ns, number, stamp, domain, scale, raw):
        capture = mapped_capture(ns, stamp, domain)
        prior = self.pending or self.last
        if capture is None or (prior and (number <= prior[0] or capture <= prior[1] or ns <= prior[2])):
            self.dropped += 1
            self.good = 0
            self.pending = None
            if self.dropped == 1 or self.dropped % 300 == 0:
                print("D430 clock rejected", self.dropped, "frame", number, "domain", domain,
                      "stamp_ms", stamp, "arrival_ns", ns, flush=True)
            return False
        if self.dropped:
            self.good += 1
            self.pending = (number, capture, ns)
            if self.good < 3:
                return False
        write_packet(self.path, ns, number, capture, scale, raw)
        self.last = (number, capture, ns)
        if self.dropped:
            print("D430 clock recovered", "frame", number, "rejected", self.dropped,
                  "age_ms", (ns - capture) / 1e6, flush=True)
            self.dropped = self.good = 0
            self.pending = None
        return True


class ControlTail:
    """允许控制 CSV 尚未创建或停写；相机重启时跳过历史数据。"""
    def __init__(self, session, pid):
        self.path = session / "control.csv"
        self.process = Path(f"/proc/{pid}")
        self.file = None
        self.skip_existing = self.path.exists()
        self.partial = b""

    def close(self):
        if self.file is not None:
            self.file.close()

    def poll(self, recorder, now):
        if not self.process.is_dir():
            raise RuntimeError("control process exited")
        if self.file is None:
            try:
                f = self.path.open("rb")
            except FileNotFoundError:
                return
            header = f.readline()
            if not header.endswith(b"\n"):
                f.close()
                return
            names = header.strip().split(b",")
            if len(names) < 102 or [names[i] for i in (0, 1, 31, 100, 101)] != [
                    b"now_ns", b"mode", b"policy_requested_profile", b"log_sequence", b"log_dropped_before"]:
                f.close()
                raise RuntimeError("unknown control layout")
            recorder.standby_index = names.index(b"step_standby") if b"step_standby" in names else None
            if self.skip_existing:
                end = f.seek(0, 2)
                f.seek(end - 1)
                if f.read(1) != b"\n":
                    self.partial = None
            self.file = f
        chunk = self.file.read(4 * 1024 * 1024)
        if self.partial is None:
            _, sep, chunk = chunk.partition(b"\n")
            if not sep:
                return
            self.partial = b""
        if chunk:
            lines = (self.partial + chunk).split(b"\n")
            self.partial = lines.pop()
            for line in lines:
                recorder.row(line)
        elif recorder.active is not None and now - recorder.watermark > 250000000:
            recorder.stop(recorder.watermark + 1000000, "rl_exit")


def follow(pipe, control, recorder, output=None):
    from capture_c import bind, close, ptr, integer, c
    wait = bind("pipeline_wait_for_frames", ptr, ptr, c.c_uint)
    extract = bind("extract_frame", ptr, ptr, integer)
    stamp = bind("get_frame_timestamp", c.c_double, ptr)
    domain = bind("get_frame_timestamp_domain", integer, ptr)
    number = bind("get_frame_number", c.c_ulonglong, ptr)
    units = bind("depth_frame_get_units", c.c_float, ptr)
    size = bind("get_frame_data_size", integer, ptr)
    data = bind("get_frame_data", ptr, ptr)
    count = 0
    publisher = LivePublisher(output) if output else None
    while True:
        group = wait(pipe, 2000)
        ns = time.monotonic_ns()
        try:
            frame = extract(group, 0)
        finally:
            close("release_frame", group)
        try:
            scale = units(frame)
            if size(frame) != 848 * 480 * 2 or not 0 < scale < 1:
                raise RuntimeError("unexpected D430 frame")
            packet = ns, number(frame), stamp(frame), domain(frame), scale, c.string_at(data(frame), size(frame))
            if publisher is None or count < 15 or publisher.push(*packet):
                recorder.push(*packet)
        finally:
            close("release_frame", frame)
        control.poll(recorder, ns)
        count += 1
        if count == 15 or (recorder.active is not None and count % 900 == 0):
            print("D430 frames", count, "log_ns", recorder.watermark, "step", recorder.active, flush=True)


def wait_idle(control, pid):
    # 启动等待遥控时日志只有表头。原进程退出后禁止跟随旧日志。
    offset = control.tell()
    while True:
        if not Path(f"/proc/{pid}").is_dir():
            raise RuntimeError("control process exited")
        end = control.seek(0, 2)
        if end - offset >= 8192:
            control.seek(end - 8192)
            tail = control.read(8192).split(b"\n")
            if len(tail) >= 3:
                row = tail[-2].split(b",")
                if (int(row[1]) == 0 and not any(int(row[i]) for i in (3, 4, 8, 81, 84, 85))
                        and 0 <= time.monotonic_ns() - int(row[0]) < 250000000):
                    control.seek(end - len(tail[-1]))
                    return
        time.sleep(.1)


def main():
    from capture_c import with_camera
    p = argparse.ArgumentParser()
    p.add_argument("session", type=Path)
    p.add_argument("--publish", type=Path)
    p.add_argument("--controller-pid", type=int)
    args = p.parse_args()
    if args.publish:
        parent = args.publish.parent.resolve(strict=True)
        if (parent.parent != Path("/dev/shm") or parent.stat().st_uid != os.getuid()
                or parent.stat().st_mode & 0o022 or args.publish.suffix == ".partial"):
            raise ValueError("use a private owned directory under /dev/shm")
        os.umask(0o027)
    pid = args.controller_pid
    if pid is None:
        meta = json.loads((args.session / "control.csv.session.partial.json").read_text())
        if meta["boot_id"] != Path("/proc/sys/kernel/random/boot_id").read_text().strip():
            raise RuntimeError("wrong boot")
        pid = meta["pid"]
    control = ControlTail(args.session, pid)
    root = args.session / "d430"
    if not root.is_dir() or not os.access(root, os.W_OK):
        root = Path.home() / "Desktop/rl-ynzz_33/step-exp02/records" / args.session.name / "d430"
    recorder = Recorder(root)
    signal.signal(signal.SIGTERM, lambda *_: exit(0))
    try:
        with_camera(lambda pipe: follow(pipe, control, recorder, args.publish))
    finally:
        control.close()
        recorder.stop(recorder.watermark, "interrupted")


if __name__ == "__main__":
    main()
