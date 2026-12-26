from pathlib import Path
import sys, time, hashlib, os
base=Path(__file__).resolve().parent
sys.path.insert(0,str(base/'runtime'))
import numpy as np
import onnxruntime as ort
print('CPUExecutionProvider',ort.__version__,np.__version__,os.sched_getaffinity(0))
opt=ort.SessionOptions()
opt.intra_op_num_threads=opt.inter_op_num_threads=1
sessions={}
for name in ['walk','jump','step']:
    path=base/'rl-deployment/models'/name
    model=path/'policy.onnx'
    sess=ort.InferenceSession(str(model),opt,providers=['CPUExecutionProvider'])
    print(name,hashlib.sha256(model.read_bytes()).hexdigest(),[(x.name,x.shape) for x in sess.get_inputs()],[x.name for x in sess.get_outputs()])
    with np.load(path/'reference-vectors-256.npz') as data:
        keys=['obs','depth','h_in'] if name=='step' else ['obs','obs_history']
        arrays={k:data[k] for k in keys}
        feeds=[{x.name:arrays[x.name][i].reshape([d if isinstance(d,int) else 1 for d in x.shape]).astype('f') for x in sess.get_inputs()} for i in range(256)]
        sessions[name]=(sess,feeds)
        out=[sess.run(None,f) for f in feeds]
        walk_key = 'reference_actions' if 'reference_actions' in data else 'actions'
        for j,k in enumerate({'walk':[walk_key],'jump':['actions'],'step':['action','h_out']}[name]):
            diff=np.abs(np.stack([r[j] for r in out]).reshape(data[k].shape)-data[k])
            print(k,'max_abs',diff.max(),'mean_abs',diff.mean())
            assert np.isfinite(diff).all() and diff.max()<1e-4
clock=time.perf_counter_ns
for name,(sess,feeds) in sessions.items():
    for mode,n in [('burst',3000),('100Hz',1000)]:
        times=[]; late=[]; target=clock()
        for i in range(n):
            if mode=='100Hz':
                delay=target-clock()
                if delay>0: time.sleep(delay/1e9)
            t=clock()
            sess.run(None,feeds[i%256])
            end=clock()
            times.append((end-t)/1e6)
            late.append((end-target)/1e6)
            target+=10000000
        print(name,mode,n,'ms p50 p95 p99 max',np.percentile(times,[50,95,99,100]),'over10',sum(t>10 for t in times))
        if mode=='100Hz': print('release_to_finish_ms_max',max(late),'deadline_misses',sum(t>10 for t in late))
