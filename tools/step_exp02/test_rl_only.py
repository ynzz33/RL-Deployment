"""无相机、无电机。覆盖开机无日志、间隔和同一会话再次投入。"""
from pathlib import Path
import os
import tempfile
import json
import numpy as np
from step_record import Recorder, ControlTail


def exercise(root):
    session = root / "session"
    control = ControlTail(session, os.getpid())
    if os.name == "nt":
        control.process = root  # Windows 主机测试没有 Linux procfs。
    rec = Recorder(root / "images")
    raw = np.full((480, 848), 1000, "<u2").tobytes()
    for i in range(150):
        rec.push(i * 33000000 + 1, i, i, 2, .001, raw)
        control.poll(rec, i * 33000000 + 2)
    assert not session.exists() and not rec.root.exists() and len(rec.frames) <= 60
    session.mkdir()
    names = ["x"] * 196
    for i, name in zip((0, 1, 31, 100, 101, 164),
                       ("now_ns", "mode", "policy_requested_profile", "log_sequence", "log_dropped_before", "step_standby")):
        names[i] = name
    path = session / "control.csv"
    path.write_text(",".join(names) + "\n")

    def row(ms, seq, profile, standby=False):
        fields = ["0"] * len(names)
        fields[164] = str(int(standby))
        fields[0], fields[1], fields[31], fields[100] = str(ms * 1000000), "2", str(profile), str(seq)
        with path.open("a") as f:
            f.write(",".join(fields) + "\n")
        control.poll(rec, ms * 1000000)

    row(5000, 1, 0)
    assert not rec.root.exists()
    row(5010, 2, 3)
    rec.push(5015000000, 151, 151, 2, .001, raw)
    row(5020, 3, 3)
    control.poll(rec, 5400000000)
    assert rec.active is None
    summary = json.loads((rec.root / "step-5010000000" / "summary.json").read_text())
    assert summary["frames"] == 1 and summary["end_ns"] == 5021000000
    row(6000, 4, 3)
    rec.push(6050000000, 170, 170, 2, .001, raw)
    row(6130, 5, 3)
    assert rec.active == 6130000000
    row(6140, 6, 0)
    assert rec.active is None
    row(6150, 7, 0, True)
    assert rec.active == 6150000000
    row(6160, 8, 3)
    row(6170, 9, 0)
    summary = json.loads((rec.root / "step-6150000000/summary.json").read_text())
    assert summary["first_step_request_ns"] == 6160000000 and rec.active is None
    control.close()


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        exercise(Path(tmp))
    print("RL only camera logging OK")
