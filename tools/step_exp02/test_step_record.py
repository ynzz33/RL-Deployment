"""用已归档 v52 前 8000 行和合成帧复核切模边界。"""
import csv
import gzip
import sys
import tempfile
import json
from pathlib import Path

import numpy as np
from step_record import Recorder


def verify(path, root):
    rec = Recorder(root)
    raw = np.full((480, 848), 1000, "<u2").tobytes()
    with gzip.open(path, "rb") as log:
        next(log)
        for i, line in enumerate(log):
            ns = int(line.split(b",", 1)[0])
            if i % 33 == 0:
                rec.push(ns + 1, i // 33, i, 2, .001, raw)
            rec.row(line)
    folder, = root.iterdir()
    summary = json.loads((folder / "summary.json").read_text())
    assert summary["start_ns"] == 505457275334 and summary["end_ns"] == 510341269444
    assert summary["reason"] == "exit" and not summary["missing"]
    frames = list(csv.DictReader((folder / "frames.csv").read_text().splitlines()))
    requests = list(csv.DictReader((folder / "requests.csv").read_text().splitlines()))
    assert len(requests) == 489 and len(frames) == summary["frames"] > 140
    assert all(summary["start_ns"] <= int(f["arrival_ns"]) < summary["end_ns"] for f in frames)
    assert (folder / "depth.bin").stat().st_size == 4 + len(frames) * (848*480*2 + 8)
    data = np.fromfile(folder / "input.f32", "<f4").reshape(-1, 27, 48)
    assert len(data) == len(frames) and (data[:, :, :3] == 0).all()
    np.testing.assert_allclose(data[:, :, 3:], 1 / 3, atol=1e-6)
    assert rec.active is None


def verify_standby(root):
    rec = Recorder(root, standby_column=True)
    raw = np.full((480, 848), 1000, np.uint16).tobytes()

    def row(seq, profile, waiting):
        fields = ["0"] * 104
        fields[0], fields[1], fields[31], fields[100], fields[-1] = (
            str(seq * 10000000), "2", str(profile), str(seq), str(int(waiting)))
        rec.row(",".join(fields).encode())

    row(1, 0, False)
    assert rec.active is None
    row(2, 0, True)
    rec.push(21000000, 10, 1000, 2, .001, raw)
    row(3, -1, True)
    row(4, 0, True)
    row(5, 3, False)
    rec.push(54000000, 11, 1033, 2, .001, raw)
    row(6, 3, False)
    row(7, 0, False)
    summary = json.loads((root / "step-20000000/summary.json").read_text())
    assert summary["frames"] == 2 and summary["first_step_request_ns"] == 50000000
    assert summary["end_ns"] == 70000000
    row(8, 0, True)
    row(9, 0, False)
    uncrossed = json.loads((root / "step-80000000/summary.json").read_text())
    assert uncrossed["first_step_request_ns"] is None and rec.active is None


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        verify_standby(Path(tmp))
    with tempfile.TemporaryDirectory() as tmp:
        verify(sys.argv[1], Path(tmp))
