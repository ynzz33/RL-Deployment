"""用两个真实 ONNX 响应本地主机 C++ 调度器，不访问硬件。"""
import argparse
import json
from pathlib import Path
import subprocess
import numpy as np
import onnxruntime as ort

p = argparse.ArgumentParser()
p.add_argument('executable')
p.add_argument('models',type=Path)
p.add_argument('report',type=Path)
args=p.parse_args()
cfg=ort.SessionOptions()
cfg.intra_op_num_threads=1
cfg.inter_op_num_threads=1
nets={i:ort.InferenceSession((args.models/name/'policy.onnx').read_bytes(),cfg,providers=['CPUExecutionProvider'])
      for i,name in ((0,'walk'),(3,'step'))}
profiles=[]
with subprocess.Popen([args.executable,'--host-onnx'], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                      text=True, bufsize=1) as child:
    try:
        for line in child.stdout:
            if line.startswith('PASS '):
                result=line.strip()
                break
            v=np.fromstring(line,dtype=np.float32,sep=' ')
            if v.size!=151 or not np.isfinite(v).all():
                raise ValueError('controller input invalid')
            index=int(v[0])
            profiles.append(index)
            out=nets[index].run(['actions'],{'obs':v[None,1:26],'obs_history':v[None,26:]})[0]
            if out.shape!=(1,6) or not np.isfinite(out).all():
                raise ValueError('invalid output')
            print(*[format(float(a),'.9g') for a in out[0]],file=child.stdin,flush=True)
        else:
            raise ValueError('controller stopped without PASS')
        if child.wait(timeout=10) or profiles!=[0]*3+[3]*40+[0]*254:
            raise ValueError('wrong request sequence')
    finally:
        if child.poll() is None:
            child.kill()
report=dict(walk_requests=profiles.count(0),step_requests=profiles.count(3),result=result,
            scope='CPU ONNX + C++ controller; synthetic sensors; no motors')
args.report.write_text(json.dumps(report,indent=2),encoding='utf-8')
print(report)
