#!/bin/bash
set -eu
cd -- "$(dirname -- "$0")"
models=rl-deployment/models
walk=1b102ae3130dec6d07d9f71545416b748158f922f42559d221b541eaff19151f
step=4fa0e229934d951b1fe920cb73ad1a810a28f82463979c2836f392effcc20ba9
jump=e8238486635a4ca61f51fe1c9902c241a957108977ff653f3c484209335b096e
build/cpu_step_check "$models/step/policy.onnx" "$step" "$models/step/vectors.bin"
build/cpu_check "$models/walk/policy.onnx" "$walk" "$models/step/policy.onnx" "$step" \
    "$models/jump/policy.onnx" "$jump" \
    "$models/walk/vectors.bin" "$models/jump/vectors.bin"
