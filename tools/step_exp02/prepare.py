"""从训练仓固定提交提取联调包，校验 ONNX 单步和递推，导出板端回放数据。"""
import argparse
import hashlib
import io
from pathlib import Path
import subprocess

import numpy as np
import onnxruntime as ort

ROOT = "ec15754:exports/fudan_ppo_step_d430/20261221_exp02_single_level_d430_v1/"
HASHES = {
    "policy.onnx": "c195981588958d4f345a03b6f4943f56b233e428a5ef157a083097840b8c0ec4",
    "reference-vectors-256.npz": "56e7c5a9cf846ca10d9ccb495c1d862a0b5dbf00d01959a36c728f1353eb4e0d",
    "interface.json": "8a395800520fd230ebf2ec531e1a880eabc964b66045acd00f036a8523624164",
    "export-check.json": "232316127904f07a912d8f128cfa6bcff2d45dc095af1c7fd165f6982f721fa9",
}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("training", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--aa-v20", action="store_true")
    args = parser.parse_args()
    root, hashes = ROOT, HASHES
    if args.aa_v20:
        root = "c7b8ccd:exports/fudan_ppo_step_d430/20261221_aa_v20_unified_d430_v1/"
        manifest = subprocess.check_output(["git", "-C", args.training, "show", root + "SHA256SUMS"])
        hashes = {name: digest for digest, name in (line.split() for line in manifest.decode().splitlines())}
        if hashes.keys() != HASHES.keys():
            raise ValueError("unexpected AA package")
    files = {}
    for name, digest in hashes.items():
        data = subprocess.check_output(["git", "-C", args.training, "show", root + name])
        if hashlib.sha256(data).hexdigest() != digest:
            raise ValueError(name)
        files[name] = data
    session = ort.InferenceSession(files["policy.onnx"], providers=["CPUExecutionProvider"])
    vectors = np.load(io.BytesIO(files["reference-vectors-256.npz"]))
    names = ["obs", "depth", "h_in", "action", "h_out"]
    arrays = {k: vectors[k] for k in names}
    resets = [0] if args.aa_v20 else [0, 64, 128, 192]
    np.testing.assert_array_equal(np.flatnonzero(arrays["h_in"][:, 0, -1] == 0), resets)
    for recurrent in (False, True):
        peak = np.zeros(2)
        for i in range(256):
            inputs = {k: arrays[k][i:i+1] for k in names[:3]}
            if i in resets:
                state = np.zeros_like(inputs["h_in"])
            if recurrent:
                inputs["h_in"] = state
            action, state = session.run(names[3:], inputs)
            for j, value in enumerate((action, state)):
                ref = arrays[names[j+3]][i:i+1]
                error = np.max(np.abs(value - ref))
                if not np.isfinite(error) or error > 1e-4:
                    raise ValueError((i, names[j+3], error))
                peak[j] = max(peak[j], error)
        print("recursive" if recurrent else "single", "max absolute action/state", peak)
    args.output.mkdir(parents=True, exist_ok=True)
    for name, data in files.items():
        (args.output / name).write_bytes(data)
    rows = np.concatenate([arrays[k].reshape(256, -1) for k in names], axis=1)
    rows.astype("<f4").tofile(args.output / "vectors.bin")
    (args.output / "SHA256SUMS").write_text(
        "".join(f"{digest}  {name}\n" for name, digest in hashes.items()),
        encoding="ascii", newline="\n")


if __name__ == "__main__":
    main()
