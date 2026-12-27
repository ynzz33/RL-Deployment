#!/bin/bash
set -eu
cd -- "$(dirname -- "$0")"
models=rl-deployment/models
walk=95216e125954c3c897c856f21d1895fe16e80b852c6ceb7b97f01bb700422f86
sm="$models/SM4500_AUTO_Jetson_FP32"
step=4fa0e229934d951b1fe920cb73ad1a810a28f82463979c2836f392effcc20ba9
jump=e8238486635a4ca61f51fe1c9902c241a957108977ff653f3c484209335b096e
build/cpu_step_check "$models/step/policy.onnx" "$step" "$models/step/vectors.bin"
PYTHONPATH="$PWD/runtime" python3 rl-deployment/tools/sm4500_vectors.py "$sm" build/sm4500-vectors.bin
build/cpu_walk_check "$sm/policy.onnx" "$walk" build/sm4500-vectors.bin
build/cpu_check "$sm/policy.onnx" "$walk" "$models/step/policy.onnx" "$step" \
    "$models/jump/policy.onnx" "$jump" \
    build/sm4500-vectors.bin "$models/jump/vectors.bin"
