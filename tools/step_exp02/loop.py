"""三段非零深度序列。由实际动作回填观测，检查跨语言递推，区别于固定向量对齐。"""
import argparse
from pathlib import Path
import subprocess

import numpy as np
import onnxruntime as ort


def replay(process, model, rows):
    previous = np.zeros(6, np.float32)
    state = np.zeros(232, np.float32)
    for i in range(64, 256):
        if i % 64 == 0:
            previous.fill(0)
            state.fill(0)
        obs = rows[i, :25].copy()
        depth = rows[i, 25:1321]
        process.stdin.write(obs.tobytes() + depth.tobytes())
        process.stdin.flush()
        actual = np.frombuffer(process.stdout.read(1553 * 4), dtype="<f4")
        obs[19:] = previous
        np.testing.assert_array_equal(actual, np.concatenate([obs, depth, state]))
        action, updated = model.run(["action", "h_out"], {
            "obs": actual[:25].reshape(1, 25),
            "depth": actual[25:1321].reshape(1, 1, 27, 48),
            "h_in": actual[1321:].reshape(1, 1, 232),
        })
        process.stdin.write(action.tobytes() + updated.tobytes())
        process.stdin.flush()
        previous = action.ravel().clip(-100, 100)
        state = updated.flatten()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("package", type=Path)
    parser.add_argument("runner")
    args = parser.parse_args()
    session = ort.InferenceSession(str(args.package / "policy.onnx"), providers=["CPUExecutionProvider"])
    data = np.fromfile(args.package / "vectors.bin", dtype="<f4").reshape(256, -1)
    with subprocess.Popen([args.runner], stdin=subprocess.PIPE, stdout=subprocess.PIPE) as proc:
        try:
            replay(proc, session, data)
            if proc.wait(timeout=10):
                raise RuntimeError("C++ session failed")
        finally:
            if proc.poll() is None:
                proc.kill()
    print("192 steps: C++ session + ONNX state and previous action OK")
