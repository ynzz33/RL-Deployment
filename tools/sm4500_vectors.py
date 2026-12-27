"""将训练交付的 FP32 单拍和分段回放向量交给板端 C++ 检查程序。"""
import sys
from pathlib import Path

import numpy as np


def write_rows(out, *arrays):
    rows = np.concatenate(arrays, axis=1)
    if rows.dtype != np.float32 or not np.isfinite(rows).all():
        raise ValueError("Invalid reference data")
    rows.astype("<f4", copy=False).tofile(out)


def convert(directory, output):
    with np.load(directory / "reference_256.npz") as single, np.load(
        directory / "replay_fp32.npz"
    ) as replay, output.open("wb") as out:
        if not np.array_equal(replay["offsets"], np.arange(11) * 1040):
            raise ValueError("Unexpected episode boundaries")
        if single["obs"].shape != (256, 25) or replay["obs"].shape != (10400, 25):
            raise ValueError("Unexpected observation count")
        write_rows(out, single["obs"], single["memory_in"], single["actions"], single["memory_out"])
        write_rows(out, replay["obs"], replay["expected_actions"], replay["expected_memory_out"])


if __name__ == "__main__":
    convert(Path(sys.argv[1]), Path(sys.argv[2]))
