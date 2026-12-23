"""独立相机服务，跟随 jetson-direct 的真实会话。没有电机发送入口。"""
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
    props = dict(line.split("=", 1) for line in subprocess.check_output(
        ["systemctl", "show", "jetson-direct.service", "-p", "InvocationID", "-p", "MainPID"],
        text=True).splitlines())
    inv, pid = props.get("InvocationID", ""), props.get("MainPID", "0")
    if re.fullmatch("[0-9a-f]{32}", inv) and pid.isdigit() and int(pid) > 0:
        folder = Path("/var/log/jetson-direct") / ("session-" + inv)
        # 主控首次投入 RL 才创建日志，实时深度发布不能等日志就绪。
        os.execv(sys.executable, [sys.executable, "-u", str(here / "step_record.py"),
                                 str(folder), "--controller-pid", pid, "--publish", str(root / "latest")])
    time.sleep(1)

