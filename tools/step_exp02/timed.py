"""使用同一段实录的深度和观测，按相对采集时间回放到隔离 tmpfs。"""
import csv
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import time
import numpy as np
from step_record import publish

folder, model, exe = map(Path, sys.argv[1:4])
obs = []
with (folder.parent.parent / "control.csv.policy.csv").open() as f:
    records = {r["request_ns"]: r for r in csv.DictReader(f) if r["event"] == "request" and r["profile"] == "3"}
with (folder / "requests.csv").open() as f:
    for request in csv.DictReader(f):
        row = records[request["request_ns"]]
        obs.append([float(row["obs_" + str(i)]) for i in range(25)])
frames = list(csv.DictReader((folder / "frames.csv").open()))
with tempfile.TemporaryDirectory(dir="/dev/shm") as tmp, (folder / "depth.bin").open("rb") as file:
    tmp = Path(tmp)
    frame = tmp / "latest"
    scale, = struct.unpack("<f", file.read(4))
    data = np.array(obs, dtype="<f4")
    if len(data) < 600:
        raise ValueError("not enough inputs")
    data[:600].tofile(tmp / "obs")
    with subprocess.Popen([exe, model / "model/exp02.engine", (model / "engine.sha256").read_text().split()[0],
                           tmp / "obs", frame, "50"]) as proc:
        # 循环播放以覆盖 TensorRT 初始化时间，仅测时序，不对齐动作标签。
        raw = []
        for row in frames:
            file.read(8)
            raw.append(file.read(848 * 480 * 2))
        base = time.monotonic_ns()
        for i in range(450):
            if proc.poll() is not None:
                break
            time.sleep(max(0, (base + i*1000000000//30 - time.monotonic_ns())/1e9))
            ns = time.monotonic_ns()
            publish(frame, ns, i+1, (time.time_ns()-8200000)/1e6, 2, scale, raw[i % len(raw)])
        sys.exit(proc.wait(timeout=3))
