"""Compare on identical recorded observations. No physical Down answers are inferred."""
from pathlib import Path
import sys,tarfile,csv,json,io
import numpy as np
from candidate import DualPolicy
train,trial,out=map(Path,sys.argv[1:])
walk=train/'exports/fudan_ppo_walk/20261211_walk_lowh_wheeldr_model4400_v3/policy.onnx'
down=train/'exports/fudan_ppo_down/20261215_center_opening_v8_model800_v3/policy.onnx'
nets=DualPolicy(down,walk)
with tarfile.open(trial) as arc:
    source=list(csv.DictReader(io.TextIOWrapper(arc.extractfile('control.csv.capture.csv'))))
rows={}
for row in source:
    if row['applied_valid']=='1' and row['profile']=='0':
        rows.setdefault((int(row['reset_count']),int(row['adopted_seq'])),row)
def arr(name,k):
    return np.array([[r[f'{name}_{i}'] for i in range(k)] for r in rows.values()],dtype=np.float32)
obs,hist,act=arr('obs',25),arr('history',125),arr('actions_raw',6)
assert np.array_equal(obs,hist[:,-25:])
pred={k:np.stack([net.run(None,dict(obs=o[None],obs_history=h[None]))[0][0] for o,h in zip(obs,hist)]) for k,net in nets.models.items()}
assert all(np.isfinite(a).all() for a in pred.values())
err=float(np.max(np.abs(pred['walk']-act)))
print('samples',len(obs),'max_walk_error',err,'down_vs_walk_abs_mean',np.mean(abs(pred['down']-act),axis=0))
out.mkdir(parents=True,exist_ok=True)
np.savez_compressed(out/'walk_input_comparison.npz',reset_and_seq=np.array(list(rows)),obs=obs,history=hist,recorded=act,**pred)
assert err<1e-4
