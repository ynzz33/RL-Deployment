"""解包后在目标机本地运行。只构建和回放到独立目录，不切服务、不打开 CAN 或串口。"""
import argparse
import hashlib
import json
from pathlib import Path
import platform
import shutil
import subprocess as sp
import tempfile

ROOT = Path(__file__).resolve().parents[2]
BASE = Path('/opt/jetson-direct/20261219-socketcan-d16-walk5400-step4300-jump080-stepwalkzero-v41')
# 复用同一 Jetson 上 v41 已验收的 FP32 引擎，逐一核对交付 ONNX 和引擎。
MODELS = {
    'walk': ('walk5400', '6bb648418b11d3464e59872aa337f09706be339f29488fd692066586ffb8c821',
             'a1df94864623cea486c43ba0370cd341be2cff1a40efbe4a22b8953b8501d647'),
    'step': ('step4300', 'd2b5910a222ef3cee90379ae4a4dedbd67b53b7185e2512a916713fdfb078d22',
             '9c63716b8fe133c5f143a814140cdaa920e65857f9de2a3f411f6764fdda6b02'),
    'jump': ('jump6500', 'e8238486635a4ca61f51fe1c9902c241a957108977ff653f3c484209335b096e',
             '1a96445004aec19eb5ce5ce6a1285c85891ec571161ce062d5b66718344ae0a5'),
}
TESTS = ['step_handoff_test', 'motor_feedback_test', 'live_input_test', 'chassis_control_test',
         'chassis_safety_test', 'board_process_test', 'config_contract_test', 'jump_policy_switch_test',
         'board_parity_test', 'rl_capture_test', 'leg_geometry_test', 'receive_epoch_test', 'socketcan_live_test']
PATTERN = ('step_handoff_regression|motor_feedback_test|live_input_integration|chassis_control_regression|'
           'chassis_safety_regression|board_process_integration|effective_configuration_contract|'
           'jump_policy_selector_regression|board_source_differential|rl_capture_correlation|'
           'leg_geometry_regression|receive_epoch_regression|socketcan_live_regression|socketcan_cli_help|'
           'socketcan_reject_retry|socketcan_runtime_rebind|socketcan_clock_transition|remote_silence_recovery|imu_counter_reset_connected|'
           'serial_rx_diagnostics|step_cli_')


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def sha(file):
    return hashlib.sha256(file.read_bytes()).hexdigest()


def verify_bundle():
    manifest = json.loads((ROOT/'files.json').read_text(encoding='utf-8'))
    for key, expected in manifest.items():
        file = ROOT/key
        require(ROOT in file.resolve().parents and sha(file)==expected, 'bad file '+key)
    for role, (name, onnx, _) in MODELS.items():
        d = ROOT/'models'/role
        meta = json.loads((d/'interface.json').read_text(encoding='utf-8'))
        require(meta['onnx_sha256'] == sha(d/'policy.onnx') == onnx, name)
        require((d/'vectors.bin').stat().st_size == 256*156*4, name+' native vectors')
    print('Walk 5400, Step 4300 and Jump 6500 delivery checks passed.')


def run(out, name, *cmd):
    with (out/name).open('wb') as log:
        print(name, flush=True)
        sp.run(list(map(str,cmd)), stdout=log, stderr=sp.STDOUT, check=True)


def prepare_release(build, release):
    app = release/'jetson_control_socketcan'
    shutil.copy2(build/app.name, app)
    start = release/'start_socketcan.sh'
    shutil.copyfile(ROOT/'deployment/systemd/socketcan'/start.name, start)
    start.chmod(0o755)
    shutil.copy2(BASE/'gs_usb.ko', release/'gs_usb.ko')
    base_env = dict(line.split('=', 1) for line in (BASE/'socketcan.env').read_text().splitlines()
                    if line.startswith(('CAN_SERIAL=', 'HIP_DEV_ID=')))
    env = {key: base_env[key] for key in ('CAN_SERIAL', 'HIP_DEV_ID')}
    env['SOCKETCAN_BINARY_SHA256'] = sha(app)
    for name, _, digest in MODELS.values():
        engine = release/(name+'.engine')
        shutil.copy2(BASE/engine.name, engine)
        require(sha(engine) == digest, 'unexpected v41 engine '+name)
        identity = name+'.identity.json'
        meta = json.loads((BASE/identity).read_text())
        meta['activation'] = False
        (release/identity).write_text(json.dumps(meta, indent=2))
        env[name.upper()+'_SHA256'] = digest
    down = release/'down800.engine'
    shutil.copy2(BASE/down.name, down)
    env['DOWN800_SHA256'] = sha(down)
    for mode in ('jump', 'down', 'down-observe', 'step', 'step-jump'):
        values = dict(env, RL_UP_MODE=mode)
        filename = 'socketcan.env' if mode == 'step-jump' else mode+'.env'
        (release/filename).write_bytes(''.join(k+'='+v+'\n' for k,v in values.items()).encode())
    return env


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--verify-only',action='store_true',help='check delivery files only')
    args=parser.parse_args()
    verify_bundle()
    if args.verify_only:
        return
    require(platform.machine()=='aarch64' and platform.system()=='Linux', 'build on the target Jetson')
    # 不在当前控制服务运转时与其实时推理争用 GPU。
    require(sp.check_output(['systemctl','show','jetson-direct','-p','MainPID','--value'],text=True).strip()=='0',
            'control service still running; only prepare during an offline maintenance window')
    out=Path(tempfile.mkdtemp(prefix='step4300-hip-recovery-',dir=ROOT))
    print('Isolated output',out,flush=True)
    build=out/'build'
    release=out/'candidate'
    release.mkdir()
    run(out,'config.log','cmake','-S',ROOT,'-B',build,'-DDIRECT_BUILD_CONTROL=ON',
        '-DDIRECT_BUILD_CONTROL_TESTS=ON','-DDIRECT_BUILD_SOCKETCAN_LIVE=ON',
        '-DDIRECT_WITH_H7_MOTOR_PROFILE=ON','-DDIRECT_BUILD_MOTOR_TESTS=ON')
    run(out,'build.log','cmake','--build',build,'-j','3','--target','jetson_control_socketcan',
        'step_engine_check',*TESTS)
    run(out,'tests.log','ctest','--test-dir',build,'-R',PATTERN,'--output-on-failure','--no-tests=error')
    env = prepare_release(build, release)
    run(out,'syntax.log','/bin/sh','-n',release/'start_socketcan.sh')
    vectors = ROOT/'models'
    run(out, 'engine-check.log', build/'step_engine_check',
        release/'walk5400.engine', env['WALK5400_SHA256'], release/'step4300.engine', env['STEP4300_SHA256'],
        vectors/'walk/vectors.bin', vectors/'step/vectors.bin',
        release/'jump6500.engine', env['JUMP6500_SHA256'], vectors/'jump/vectors.bin')
    info = dict(status='offline_only', base=str(BASE), activation=False, mode='step-jump',
                models={role: spec[0] for role, spec in MODELS.items()}, binary_sha256=env['SOCKETCAN_BINARY_SHA256'])
    (release/'candidate.json').write_text(json.dumps(info, indent=2))
    print((out/'engine-check.log').read_text())
    print('Candidate prepared. No service, device or active configuration changed.')


if __name__ == '__main__':
    main()
