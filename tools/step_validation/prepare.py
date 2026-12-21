"""从训练仓核对两套交付，生成不依赖设备的 FP32 验收数据。"""
import argparse
import hashlib
import json
import subprocess
from pathlib import Path

import numpy as np
import onnxruntime as ort

COMMIT = '19be357add5938784b3cf8e21569d95bf0f233df'
PACKAGES = {
    'walk': ('exports/fudan_ppo_walk/20261219_walk_pitch_step3_only_model5400_v3',
             '7e6fad9648afcbdb337303023ffabbd5e0d656f89db82ea6410079cc2fe6682a'),
    'step': ('exports/fudan_ppo_step/20261219_sysid4400_1p5mps_v20_model4300_v3',
             '6dc61b7695b7f4bd781c4faf34ec42d91380121fb4bcffcf4ec936f489c63bc7'),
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
    for name, (path, checkpoint) in PACKAGES.items():
        # 从交付提交读取原始字节，避免 Windows 检出时改变 JSON 换行。
        src = args.output / name
        src.mkdir(exist_ok=True)
        for f in ('policy.onnx', 'interface.json', 'reference-vectors-256.npz', 'export-check.json', 'SHA256SUMS'):
            value = subprocess.check_output(['git', 'show', COMMIT + ':' + path + '/' + f],
                                            cwd=args.training)
            (src / f).write_bytes(value)
        meta = json.loads((src / 'interface.json').read_text(encoding='utf-8'))
        expected = {'policy.onnx', 'interface.json', 'reference-vectors-256.npz', 'export-check.json'}
        for line in (src / 'SHA256SUMS').read_text().splitlines():
            digest, key = line.split()
            require(key in expected, 'unexpected package entry')
            expected.remove(key)
            require(hashlib.sha256((src / key).read_bytes()).hexdigest() == digest, key)
        require(not expected and meta['checkpoint_sha256'] == checkpoint, 'wrong package')
        require(meta['control_timing'] == dict(physics_dt_s=.001, pd_dt_s=.005, policy_dt_s=.01), 'timing')
        if name == 'step':
            require(meta['training_control'] == dict(leg_stiffness=20., leg_damping=1.,
                                                     wheel_stiffness=.1, wheel_damping=0.), 'PD')
        contract = {k: meta[k] for k in ('contract', 'reset_contract', 'history_preprocessing',
                    'input', 'output', 'policy_dt_s', 'pd_dt_s', 'control_timing',
                    'additional_action_delay_s', 'additional_sensor_delay_s', 'runtime_disturbances')}
        net = ort.InferenceSession((src / 'policy.onnx').read_bytes(), opts, providers=['CPUExecutionProvider'])
        require({v.name: v.shape for v in net.get_inputs()} == {'obs': [1, 25], 'obs_history': [1, 125]}
                and [(v.name, v.shape) for v in net.get_outputs()] == [('actions', [1, 6])]
                and all(v.type == 'tensor(float)' for v in net.get_inputs()+net.get_outputs()), 'IO mismatch')
        with np.load(src / 'reference-vectors-256.npz', allow_pickle=False) as data:
            x = np.column_stack((data['obs'], data['obs_history'])).astype('<f4')
            y = data['pytorch_actions' if name == 'walk' else 'actions'].astype('<f4')
        require(x.shape == (256, 150) and y.shape == (256, 6)
                and np.isfinite(x).all() and np.isfinite(y).all(), 'reference data')
        if name == 'walk':
            baseline, walk_y = contract, y
        else:
            require(contract == baseline and not np.array_equal(y, walk_y),
                    'incompatible interfaces or duplicate policy')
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
