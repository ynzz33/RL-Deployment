"""解包后在目标机本地运行。只构建和回放到独立目录，不切服务、不打开 CAN 或串口。"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import shutil
import subprocess as sp
import tempfile

ROOT = Path(__file__).resolve().parents[2]
BASE = Path('/opt/jetson-direct/20261216-socketcan-d16-jump-mit54-v18')
WALK = 'bf5ff634476b8b9c3876b9cba188f889795e4a636f502ad66dc3ffce02f38ddc'
JUMP = 'e62bfb23136609f334de7f0fd0dad75bc2c1358133f6546d96e460c477259711'
CONVERTER = Path('/home/imca/rl-ynzz_33/walk-sysid-antishake4000-5dd191a-stage/build/jetson_rl')
TESTS = ['step_handoff_test', 'motor_feedback_test', 'live_input_test', 'chassis_control_test',
         'chassis_safety_test', 'board_process_test', 'config_contract_test', 'jump_policy_switch_test',
         'board_parity_test', 'rl_capture_test', 'leg_geometry_test', 'receive_epoch_test', 'socketcan_live_test']
PATTERN = ('step_handoff_regression|motor_feedback_test|live_input_integration|chassis_control_regression|'
           'chassis_safety_regression|board_process_integration|effective_configuration_contract|'
           'jump_policy_selector_regression|board_source_differential|rl_capture_correlation|'
           'leg_geometry_regression|receive_epoch_regression|socketcan_live_regression|socketcan_cli_help|'
           'socketcan_reject_retry|socketcan_clock_transition|remote_silence_recovery|imu_counter_reset_connected|'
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
    for role, iteration in [('step',3300), ('walk',4400)]:
        d = ROOT/'models'/role
        meta=json.loads((d/'interface.json').read_text())
        require(meta['checkpoint_iterations']==iteration and meta['onnx_sha256']==sha(d/'policy.onnx'), role)
        require((d/'vectors.bin').stat().st_size==256*156*4, role+' native vectors')
        require(len((d/'SHA256SUMS').read_text().splitlines())==4, role+' delivery list')
        for line in (d/'SHA256SUMS').read_text().splitlines():
            digest, name = line.split()
            require(sha(d/name)==digest, role+' '+name)
    print('Walk 4400 and Step 3300 delivery checks passed.')


def run(out, name, *cmd):
    with (out/name).open('wb') as log:
        print(name, flush=True)
        sp.run(list(map(str,cmd)), stdout=log, stderr=sp.STDOUT, check=True)


def build_engine(out, engine):
    model = ROOT/'models/step/policy.onnx'
    tool = Path('/usr/src/tensorrt/bin/trtexec')
    if tool.is_file() or shutil.which('trtexec'):
        run(out,'convert.log',tool if tool.is_file() else 'trtexec','--onnx='+str(model),
            '--saveEngine='+str(engine),'--noTF32','--skipInference')
    else:
        require(CONVERTER.is_file(), 'missing trtexec and local FP32 converter')
        run(out,'convert.log',CONVERTER,'convert','--onnx',model,'--engine',engine,'--sha',sha(model))
        require('precision=FP32_no_TF32' in Path(str(engine)+'.meta').read_text(), 'converter precision')
    require(engine.stat().st_size>0, 'empty Step engine')


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--verify-only',action='store_true',help='check delivery files only')
    args=parser.parse_args()
    verify_bundle()
    if args.verify_only:
        return
    require(platform.machine()=='aarch64' and platform.system()=='Linux', 'build on the target Jetson')
    require(sha(BASE/'policy4400.engine')==WALK and sha(BASE/'policy5500.engine')==JUMP,'unexpected v18 baseline')
    # 不在当前控制服务运转时与其实时推理争用 GPU。
    require(sp.check_output(['systemctl','show','jetson-direct','-p','MainPID','--value'],text=True).strip()=='0',
            'control service still running; only prepare during an offline maintenance window')
    out=Path(tempfile.mkdtemp(prefix='step3300-v19-',dir=ROOT))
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
    for name in ['policy4400.engine','policy5500.engine','down800.engine','gs_usb.ko']:
        shutil.copy2(BASE/name, release/name)
    app=release/'jetson_control_socketcan'
    shutil.copy2(build/app.name,app)
    start=release/'start_socketcan.sh'
    shutil.copyfile(ROOT/'deployment/systemd/socketcan/start_socketcan.sh',start)
    start.chmod(0o755)
    run(out,'syntax.log','/bin/sh','-n',start)
    engine=release/'step3300.engine'
    build_engine(out,engine)
    run(out,'engine-check.log',build/'step_engine_check',release/'policy4400.engine',WALK,engine,sha(engine),
        ROOT/'models/walk/vectors.bin',ROOT/'models/step/vectors.bin')
    info={'status':'offline_only','base':str(BASE),'build':'step3300-v19-mit54',
          'step':'20261216_sysid4400_1p5mps_v19_model3300_v3','walk':'20261211_walk_lowh_wheeldr_model4400_v3',
          'step_engine_sha256':sha(engine),'walk_engine_sha256':WALK,'hip_mit_range_nm':54,
          'hip_output_limit_nm':40,'profile':{'walk':0,'jump':1,'down':2,'step':3},
          'ground_truth_available':False,'handoff':'manual','activation':False}
    env={'CAN_SERIAL':'CCAF510254B034A6ABE2514654730054','HIP_DEV_ID':'0',
         'SOCKETCAN_BINARY_SHA256':sha(app),'STEP3300_SHA256':sha(engine),
         'DOWN800_SHA256':sha(release/'down800.engine')}
    for mode in ['jump','down','step']:
        values=dict(env,RL_UP_MODE=mode)
        (release/(mode+'.env')).write_text(''.join(k+'='+v+'\n' for k,v in values.items()))
    (release/'candidate.json').write_text(json.dumps(info,indent=2))
    print((out/'engine-check.log').read_text())
    print('Candidate prepared. No service, device or active configuration changed.')


if __name__=='__main__':
    main()
