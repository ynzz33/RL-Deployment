"""同次开机的实录逐帧通过 tmpfs 接口比对，不访问硬件。"""
import csv
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
from step_record import publish

root = Path(sys.argv[1])
with tempfile.TemporaryDirectory(dir="/dev/shm") as d, (root / "depth.bin").open("rb") as src:
    path = Path(d) / "latest"
    rows = list(csv.DictReader((root / "frames.csv").read_text().splitlines()))
    scale, = struct.unpack("<f", src.read(4))
    with subprocess.Popen([sys.argv[2], root / "input.f32", str(len(rows))],
                          stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True) as proc:
        for row in rows:
            src.read(8)
            publish(path, int(row["arrival_ns"]), int(row["frame"]), float(row["device_ms"]),
                    int(row["domain"]), scale, src.read(848 * 480 * 2))
            print(path, file=proc.stdin, flush=True)
            if proc.stdout.readline().strip() != "OK":
                raise RuntimeError(row["frame"])
        proc.stdin.close()
        if proc.wait(timeout=5):
            raise RuntimeError("packet test failed")
