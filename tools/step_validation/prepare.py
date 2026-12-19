"""从训练仓核对两套交付，生成不依赖设备的 FP32 验收数据。"""
import argparse
import hashlib
import json
import subprocess
from pathlib import Path

import numpy as np
import onnxruntime as ort

PACKAGES = {
    'walk': ('exports/fudan_ppo_walk/20261211_walk_lowh_wheeldr_model4400_v3', 4400),
    'step': ('exports/fudan_ppo_step/20261216_sysid4400_1p5mps_v19_model3300_v3', 3300),
}


def require(ok, message):
    if not ok:
        raise ValueError(message)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('training', type=Path)
    ap.add_argument('output', type=Path)
    args = ap.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    opts = ort.SessionOptions()
    opts.intra_op_num_threads = 1
    opts.inter_op_num_threads = 1
    reports = {}
    for name, (path, iteration) in PACKAGES.items():
        # 从交付提交读取原始字节，避免 Windows 检出时改变 JSON 换行。
        src = args.output / name
        src.mkdir(exist_ok=True)
        for f in ('policy.onnx', 'interface.json', 'reference-vectors-256.npz', 'export-check.json', 'SHA256SUMS'):
            value = subprocess.check_output(['git', 'show', '2ced74e072d1767e5bb6eab0e4358bd8a4eeeaac:' + path + '/' + f],
                                            cwd=args.training)
            (src / f).write_bytes(value)
        meta = json.loads((src / 'interface.json').read_text(encoding='utf-8'))
        expected = {'policy.onnx', 'interface.json', 'reference-vectors-256.npz', 'export-check.json'}
        for line in (src / 'SHA256SUMS').read_text().splitlines():
            digest, key = line.split()
            require(key in expected, 'unexpected package entry')
            expected.remove(key)
            require(hashlib.sha256((src / key).read_bytes()).hexdigest() == digest, key)
        require(not expected and meta['checkpoint_iterations'] == iteration, 'wrong package')
        require(meta['control_timing'] == dict(physics_dt_s=.001, pd_dt_s=.005, policy_dt_s=.01)
                and meta['training_control'] == dict(leg_stiffness=20., leg_damping=1.,
                                                     wheel_stiffness=.1, wheel_damping=0.), 'PD or timing')
        ignore = {'checkpoint_iterations', 'training_command_sampling', 'checkpoint_sha256',
                  'training_posture_reward', 'cpu_onnx_max_abs_error', 'onnx_sha256'}
        contract = {k: v for k, v in meta.items() if k not in ignore}
        net = ort.InferenceSession((src / 'policy.onnx').read_bytes(), opts, providers=['CPUExecutionProvider'])
        require({v.name: v.shape for v in net.get_inputs()} == {'obs': [1, 25], 'obs_history': [1, 125]}
                and [(v.name, v.shape) for v in net.get_outputs()] == [('actions', [1, 6])]
                and all(v.type == 'tensor(float)' for v in net.get_inputs()+net.get_outputs()), 'IO mismatch')
        with np.load(src / 'reference-vectors-256.npz', allow_pickle=False) as data:
            x = np.column_stack((data['obs'], data['obs_history'])).astype('<f4')
            y = data['actions'].astype('<f4')
        require(x.shape == (256, 150) and y.shape == (256, 6)
                and np.isfinite(x).all() and np.isfinite(y).all(), 'reference data')
        if name == 'walk':
            baseline, inputs, walk_y = contract, x, y
        else:
            require(contract == baseline and np.array_equal(inputs, x)
                    and not np.array_equal(y, walk_y), 'incompatible interfaces or duplicate policy')
        pred = np.vstack([net.run(['actions'], {'obs': v[None, :25], 'obs_history': v[None, 25:]})[0]
                          for v in x])
        err = float(np.max(np.abs(pred - y)))
        require(np.isfinite(pred).all() and err < 1.e-4, 'reference error')
        np.column_stack((x, y)).astype('<f4').tofile(src / 'vectors.bin')
        reports[name] = dict(package=Path(path).name, vectors=len(x), max_abs_error=err)
        print(name, reports[name])
    (args.output / 'onnx-check.json').write_text(json.dumps(reports, indent=2), encoding='utf-8')


if __name__ == '__main__':
    main()
