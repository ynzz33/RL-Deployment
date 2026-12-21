"""从训练仓固定提交提取 Jump v8 6500 交付并在部署侧生成 CPU 参考向量。

只读取训练仓的 git 对象，输出只写部署侧目录；不连接设备。
"""
import argparse
import hashlib
import json
import subprocess
from pathlib import Path

import numpy as np
import onnx
import onnxruntime as ort

PACKAGE = 'exports/fudan_ppo_jump/20261218-v8-short-delay-6500'
COMMIT = 'f2390b6a387442cc71de25a0e18982901f2db78d'
ONNX_SHA256 = 'e8238486635a4ca61f51fe1c9902c241a957108977ff653f3c484209335b096e'
CHECKPOINT_SHA256 = '3e4295c5a866106609eaae7943c95cbe5fa209649bde035085902d682f60aeb1'
PACKAGE_FILES = (
    'MODEL-HANDOFF.md', 'README.md', 'SHA256SUMS', 'export_jump6500.py',
    'interface.json', 'policy.onnx', 'reference-actions.bin', 'reference-inputs.bin',
    'reference-vectors-256.npz', 'stage-and-verify.sh', 'verify_jetson.py'
)


def require(ok, message):
    if not ok:
        raise ValueError(message)


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('training', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()

    dest = args.output / 'models' / 'jump'
    dest.mkdir(parents=True, exist_ok=True)
    for name in PACKAGE_FILES:
        data = subprocess.check_output(['git', 'show', COMMIT + ':' + PACKAGE + '/' + name],
                                       cwd=args.training)
        (dest / name).write_bytes(data)

    for line in (dest / 'SHA256SUMS').read_text(encoding='utf-8').splitlines():
        digest, name = line.split()
        require(sha256((dest / name).read_bytes()) == digest, 'package checksum ' + name)
    require(sha256((dest / 'policy.onnx').read_bytes()) == ONNX_SHA256, 'ONNX identity')
    meta = json.loads((dest / 'interface.json').read_text(encoding='utf-8'))
    require(meta['onnx_sha256'] == ONNX_SHA256 and
            meta['checkpoint_sha256'] == CHECKPOINT_SHA256 and
            meta['iterations'] == 6500 and
            meta['control_timing'] == dict(physics_dt=.001, pd_dt=.005, policy_dt=.01),
            'interface model identity')
    require(meta['control'] == dict(decimation=10, pd_decimation=5, leg_stiffness=20.0,
                                    leg_damping=1.0, leg_position_scale=0.5,
                                    wheel_stiffness=0.1, wheel_damping=0.0,
                                    wheel_velocity_scale=10.0, max_wheel_velocity=150.0,
                                    nominal_leg_positions=meta['control']['nominal_leg_positions']),
            'control contract')
    require(meta['command_scale'] == [3.0, 0.25, 5.0], 'Jump command scale')

    model = onnx.load(str(dest / 'policy.onnx'))
    onnx.checker.check_model(model, full_check=True)
    require(model.ir_version == 8 and [(o.domain, o.version) for o in model.opset_import] == [('', 17)],
            'opset')
    options = ort.SessionOptions()
    options.intra_op_num_threads = 1
    options.inter_op_num_threads = 1
    session = ort.InferenceSession((dest / 'policy.onnx').read_bytes(), options,
                                   providers=['CPUExecutionProvider'])
    require([(x.name, x.type, x.shape) for x in session.get_inputs()] ==
            [('obs', 'tensor(float)', [1, 25]), ('obs_history', 'tensor(float)', [1, 125])] and
            [(x.name, x.type, x.shape) for x in session.get_outputs()] ==
            [('actions', 'tensor(float)', [1, 6])], 'IO contract')

    with np.load(dest / 'reference-vectors-256.npz', allow_pickle=False) as data:
        obs, history, actions = data['obs'], data['obs_history'], data['actions']
    x = np.column_stack((obs, history)).astype('<f4')
    require(x.shape == (256, 150) and actions.shape == (256, 6) and
            np.isfinite(x).all() and np.isfinite(actions).all(), 'reference data')
    require((dest / 'reference-inputs.bin').read_bytes() == x.tobytes(), 'reference inputs')
    require((dest / 'reference-actions.bin').read_bytes() == actions.astype('<f4').tobytes(),
            'reference actions')
    actual = np.vstack([session.run(['actions'], {'obs': v[None, :25], 'obs_history': v[None, 25:]})[0]
                        for v in x]).astype('<f4')
    require(np.isfinite(actual).all(), 'nonfinite output')
    error = np.abs(actual.astype(np.float64) - actions.astype(np.float64))
    worst = float(error.max())
    require(worst < 1.e-4, 'ONNX reference error')
    np.column_stack((x, actions)).astype('<f4').tofile(dest / 'vectors.bin')
    report = dict(source_commit=COMMIT, package=PACKAGE, checkpoint_iterations=6500,
                  checkpoint_sha256=CHECKPOINT_SHA256, onnx_sha256=ONNX_SHA256,
                  samples=256, max_abs_error=worst, mean_abs_error=float(error.mean()),
                  provider='CPUExecutionProvider', onnx_full_check=True,
                  scope='Numerical export verification only; behavior and board validation are separate.')
    (args.output / 'onnx-check.json').write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
    print(json.dumps(report))


if __name__ == '__main__':
    main()
