"""Export the archived 2027 actor with 256 deterministic reference vectors."""
from pathlib import Path
import hashlib
import json
import runpy
import numpy as np
import onnx
import onnxruntime as ort
import torch
from torch import nn

training = Path("C:/Users/ynz/Desktop/wheelleg_rl_2026/wheelleg_RL_2026-26_wheelleg")
checkpoint_path = training / "artifacts/2027_wheelleg/models/20261129_model4000_flat_4096.pt"
checkpoint = torch.load(checkpoint_path, map_location="cpu", weights_only=False)
assert checkpoint["contract"] == "2027-wheelleg-walk-physical25-history125-v1"
assert hashlib.sha256(checkpoint_path.read_bytes()).hexdigest() == "4ecd551caab5e530fffffad7f35581196afde7177e2032dd369ec44282a0f2e0"
network_class = runpy.run_path(str(training / "mjlab_training/src/ct_mjlab/rsl_rl/modules/actor_critic_sequence.py"))["ActorCriticSequence"]
network = network_class(25, 144, 6, 125, 3, encoder_hidden_dims=[128,64],
                       actor_hidden_dims=[128,64,32], critic_hidden_dims=[256,128,64],
                       activation="elu", init_noise_std=.5)
network.load_state_dict(checkpoint["model_state_dict"], strict=True)
network.eval()

class Actor(nn.Module):
    def __init__(self):
        super().__init__()
        self.encoder = network.encoder
        self.actor = network.actor

    def forward(self, obs, obs_history):
        return self.actor(torch.cat((obs, self.encoder(obs_history)), -1))

output = training / "exports/2027_wheelleg/20261129_model4000_cubeai"
output.mkdir(parents=True, exist_ok=False)
torch.manual_seed(4000)
obs, history = torch.randn(256,25), torch.randn(256,125)
path = output / "policy.onnx"
torch.onnx.export(Actor().eval(), (obs[:1],history[:1]), path, dynamo=False,
                  opset_version=17, input_names=["obs","obs_history"], output_names=["actions"])
onnx.checker.check_model(onnx.load(path))
session = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
actual = np.concatenate([session.run(None, {"obs":obs[i:i+1].numpy(),
                         "obs_history":history[i:i+1].numpy()})[0] for i in range(256)])
with torch.no_grad():
    expected = network.act_inference(obs,history)[0].numpy()
assert np.allclose(actual,expected,atol=2e-5,rtol=1e-5)
np.savez(output/"reference-vectors-256.npz",obs=obs.numpy(),obs_history=history.numpy(),actions=expected)
metadata = {k:checkpoint[k] for k in ["contract","control","control_timing","reset_contract","robot"]}
metadata.update(checkpoint_sha256=hashlib.sha256(checkpoint_path.read_bytes()).hexdigest(),
                onnx_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                inputs={"obs":[1,25],"obs_history":[1,125]},outputs={"actions":[1,6]},
                max_abs_error=float(np.max(np.abs(actual-expected))),hardware_verified=False)
(output/"interface.json").write_text(json.dumps(metadata,indent=2),encoding="utf-8",newline="\n")
(output/".gitattributes").write_text("* -text\n",encoding="utf-8",newline="\n")
(output/"SHA256SUMS").write_text("".join(hashlib.sha256(p.read_bytes()).hexdigest()+"  "+p.name+"\n"
 for p in sorted(output.iterdir())),encoding="utf-8",newline="\n")
print(output, metadata["max_abs_error"])
