import os
import tempfile
import threading
import time
from pathlib import Path
from step_record import wait_idle

with tempfile.TemporaryDirectory() as tmp:
    path = Path(tmp) / "test.csv"
    path.write_bytes(b"header\n")
    done = threading.Event()

    def wait():
        with path.open("rb") as f:
            f.readline()
            wait_idle(f, os.getpid())
            done.set()

    thread = threading.Thread(target=wait, daemon=True)
    thread.start()
    for enabled in (1, 0):
        time.sleep(.15)
        assert not done.is_set()
        row = ["0"] * 120
        row[0] = str(time.monotonic_ns())
        row[81] = str(enabled)
        with path.open("a") as out:
            out.write((",".join(row) + "\n") * 48)
    assert done.wait(1)
    print("header-only, enabled rejection, fresh idle OK")
