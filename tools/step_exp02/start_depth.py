"""独立相机服务，跟随 jetson-direct 的真实会话。没有电机发送入口。"""
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time

here = Path(__file__).resolve().parent
root = Path("/dev/shm/step-exp02")
root.mkdir(mode=0o700, exist_ok=True)
if root.is_symlink() or root.stat().st_uid != os.getuid() or root.stat().st_mode & 0o077:
    raise RuntimeError("unsafe frame directory")
while True:
    inv = subprocess.check_output(
        ["systemctl", "show", "jetson-direct.service", "-p", "InvocationID", "--value"],
        text=True).strip()
    if re.fullmatch("[0-9a-f]{32}", inv):
        folder = Path("/var/log/jetson-direct") / ("session-" + inv)
        try:
            meta = json.loads((folder / "control.csv.session.partial.json").read_text())
            if (meta["boot_id"] == Path("/proc/sys/kernel/random/boot_id").read_text().strip()
                    and (folder / "control.csv").stat().st_size > 0):
                print("D430 following", inv, flush=True)
                os.execv(sys.executable, [sys.executable, "-u", str(here / "step_record.py"),
                                         str(folder), "--publish", str(root / "latest")])
        except (FileNotFoundError, json.JSONDecodeError):
            pass
    time.sleep(1)

