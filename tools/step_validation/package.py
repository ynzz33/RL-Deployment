"""打包本地已测源码、交付模型和检查结果。不会连接 Jetson。"""
from pathlib import Path
import io
import sys
import json
import hashlib
import tarfile
import subprocess
import tempfile
import argparse

root=Path(__file__).resolve().parents[2]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('stage', type=Path, help='已测试的源代码快照，含 step-all.log')
parser.add_argument('output', type=Path, help='压缩包输出目录')
parser.add_argument('data', type=Path, help='含 models/{walk,step,jump} 及两份 ONNX 验证记录')
args = parser.parse_args()
stage, out, data = args.stage.resolve(), args.output.resolve(), args.data.resolve()
out.mkdir(parents=True,exist_ok=True)
prefix='walk5400-step4300-jump6500-independent-limits'
archive=out/(prefix+'.tar.gz')
files={}


def put(path,name):
    if name in files:
        raise ValueError('duplicate '+name)
    b=path.read_bytes()
    if path.suffix in ('.sh','.py','.md'):
        b=b.replace(b'\r\n',b'\n')
    files[name]=b


for name in ['src','include','tests','tools','deployment/systemd/socketcan','deployment/step3300']:
    for p in sorted((root/name).rglob('*')):
        if p.is_file() and '__pycache__' not in p.parts and p.suffix not in ('.pyc','.o','.obj','.exe'):
            key=p.relative_to(root).as_posix()
            if (name in ['src','include','tests'] and p.read_bytes()!=(stage/key).read_bytes()):
                raise RuntimeError('untested source '+key)
            put(p,key)
if (stage/'CMakeLists.txt').read_bytes()!=(root/'CMakeLists.txt').read_bytes():
    raise RuntimeError('untested CMake inputs')
put(root/'CMakeLists.txt','CMakeLists.txt')
put(root/'docs/Walk5400_Step4300_v38部署与交接.md','README.md')
for role in ('walk','step','jump'):
    model = data/'models'/role
    for filename in ('SHA256SUMS','vectors.bin'):
        put(model/filename, 'models/'+role+'/'+filename)
    for line in (model/'SHA256SUMS').read_text().splitlines():
        digest, filename = line.split()
        path = model/filename
        if Path(filename).name != filename or path.resolve().parent != model.resolve():
            raise ValueError('invalid model path '+filename)
        content = path.read_bytes()
        if hashlib.sha256(content).hexdigest() != digest:
            raise ValueError('invalid model member '+filename)
        files['models/'+role+'/'+filename] = content
put(data/'models/onnx-check.json','evidence/walk-step-onnx.json')
put(data/'onnx-check.json','evidence/jump-onnx.json')
put(stage/'step-all.log','evidence/host-tests.log')
files['files.json']=json.dumps({k:hashlib.sha256(v).hexdigest() for k,v in files.items()},indent=1).encode()
with tarfile.open(archive,'w:gz',compresslevel=6) as tar:
    for name,content in files.items():
        info=tarfile.TarInfo(prefix+'/'+name)
        info.mode=0o755 if name.endswith('.sh') else 0o644
        info.size=len(content)
        tar.addfile(info,io.BytesIO(content))
with tempfile.TemporaryDirectory() as td:
    with tarfile.open(archive,'r:gz') as tar:
        tar.extractall(td,filter='data')
    spath=Path(td)/prefix
    subprocess.run([sys.executable,spath/'deployment/step3300/prepare_jetson.py','--verify-only'],check=True)
    (spath/'models/step/vectors.bin').write_bytes(b'bad')
    test=subprocess.run([sys.executable,spath/'deployment/step3300/prepare_jetson.py','--verify-only'],
                        capture_output=True)
    if not test.returncode or b'bad file models/step/vectors.bin' not in test.stderr:
        raise RuntimeError('corruption test failed')
print('archive verified, tamper detected;',len(files),'files,',archive.stat().st_size,'bytes')
