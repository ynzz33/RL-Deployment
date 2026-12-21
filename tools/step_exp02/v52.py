"""用 v52 C++ 控制核心回放旧三模型与视觉 Step。支持合成深度或 D430 记录。"""
import argparse
import hashlib
from pathlib import Path
import struct
import subprocess
import tempfile

import numpy as np
import onnxruntime as ort

MODELS = {
    0: ("fudan_ppo_walk/20261219_walk_pitch_step3_only_model5400_v3",
        "6bb648418b11d3464e59872aa337f09706be339f29488fd692066586ffb8c821"),
    1: ("fudan_ppo_jump/20261218-v8-short-delay-6500",
        "e8238486635a4ca61f51fe1c9902c241a957108977ff653f3c484209335b096e"),
    3: ("fudan_ppo_step/20261216_sysid4400_1p5mps_v19_model3300_v3",
        "5a56c2165261f402975e38782d03a4b8b2143b57eb9e0d22db14522ecf6291eb"),
    4: ("", "c195981588958d4f345a03b6f4943f56b233e428a5ef157a083097840b8c0ec4"),
}


def synthetic(path):
    with path.open("xb") as file:
        file.write(struct.pack("<f", .001))
        for i in range(13):
            file.write(struct.pack("<q", i * 1000000000 // 30))
            file.write(np.full((480, 848), 1500 - i * 30, dtype="<u2").tobytes())


def replay(proc, models):
    counts = dict.fromkeys(MODELS, 0)
    last = None
    resets = 0
    while tag := proc.stdout.read(1):
        key = tag[0]
        counts[key] += 1
        data = np.frombuffer(proc.stdout.read((1550 if key == 4 else 150) * 4), dtype="<f4")
        obs = data[:25].reshape(1, 25)
        if key == 4:
            depth = data[25:1321].reshape(1, 1, 27, 48)
            state = data[1321:].reshape(1, 1, 229)
            if last != 4:
                resets += 1
                np.testing.assert_array_equal(state, 0)
                np.testing.assert_array_equal(obs[:, 19:], 0)
            else:
                np.testing.assert_array_equal(state, outputs[1])
                np.testing.assert_array_equal(obs[:, 19:], outputs[0].clip(-100, 100))
            outputs = models[key].run(["action", "h_out"], {"obs": obs, "depth": depth, "h_in": state})
        else:
            history = data[25:].reshape(1, 125)
            if last == 4:
                np.testing.assert_array_equal(obs[:, 19:], 0)
                np.testing.assert_array_equal(history, np.tile(obs, (1, 5)))
            outputs = models[key].run(["actions"], {"obs": obs, "obs_history": history})
        proc.stdin.write(b"".join(x.tobytes() for x in outputs))
        proc.stdin.flush()
        last = key
    if proc.wait(timeout=10) or resets != 3 or counts[4] != 54 or not all(counts.values()):
        raise RuntimeError((counts, resets))
    print("v52 ONNX calls", counts, "vision resets", resets)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("training", type=Path)
    p.add_argument("package", type=Path)
    p.add_argument("runner")
    p.add_argument("--depth", type=Path)
    p.add_argument("--age-ms", required=True, type=int)
    args = p.parse_args()
    models = {}
    for key, (folder, sha) in MODELS.items():
        root = args.package if key == 4 else args.training / "exports" / folder
        data = (root / "policy.onnx").read_bytes()
        if hashlib.sha256(data).hexdigest() != sha:
            raise ValueError(root)
        models[key] = ort.InferenceSession(data, providers=["CPUExecutionProvider"])
    with tempfile.TemporaryDirectory() as tmp:
        path = args.depth or Path(tmp) / "synthetic.bin"
        if not args.depth:
            synthetic(path)
        with subprocess.Popen([args.runner, path, str(args.age_ms)],
                              stdin=subprocess.PIPE, stdout=subprocess.PIPE) as proc:
            try:
                replay(proc, models)
            finally:
                if proc.poll() is None:
                    proc.kill()


if __name__ == "__main__":
    main()
