"""打包本地已测源码、交付模型和检查结果。不会连接 Jetson。"""
from pathlib import Path
import io
import sys
import json
import hashlib
import tarfile
import subprocess
import tempfile

root=Path(__file__).resolve().parents[2]
data=root/'build-step3300-v19'
stage=Path(sys.argv[1]).resolve()
out=Path(sys.argv[2]).resolve()
out.mkdir(parents=True,exist_ok=True)
prefix='step3300-v19-mit54'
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
put(root/'docs/Step3300部署与交接.md','README.md')
for p in (data/'models').rglob('*'):
    if p.is_file():
        put(p,p.relative_to(data).as_posix())
for p in (data/'sim').glob('*'):
    if p.suffix in ('.csv','.npz','.json'):
        put(p,'evidence/sim/'+p.name)
put(data/'controller-check.json','evidence/controller-check.json')
put(stage/'step-all.log','evidence/host-tests.log')
put(data/'arm-check.log','evidence/arm-check.log')
put(data/'training.md','evidence/training.md')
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
