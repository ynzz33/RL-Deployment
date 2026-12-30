#!/bin/bash
set -eu
cd -- "$(dirname -- "$0")"
models=rl-deployment/models
sm_sha=95216e125954c3c897c856f21d1895fe16e80b852c6ceb7b97f01bb700422f86
walk=5941c68957d1cfc90127615bb2c2a64c121373288ccef815093ef459d6411279
w="$models/20261230_walk_mixed_200mm_model8300_v3"
s="$models/20261230_aa_v20_impact25_d430_g036"
sm="$models/SM4500_AUTO_Jetson_FP32"
step=a7cfea82fbf41192d423f3ecea3c566d8f556dd1f966c20846a4cef957113702
jump=e8238486635a4ca61f51fe1c9902c241a957108977ff653f3c484209335b096e
build/cpu_step_check "$s/policy.onnx" "$step" "$s/vectors.bin"
PYTHONPATH="$PWD/runtime" python3 rl-deployment/tools/sm4500_vectors.py "$sm" build/sm4500-vectors.bin
build/cpu_walk_check "$sm/policy.onnx" "$sm_sha" build/sm4500-vectors.bin "$w/policy.onnx" "$walk"
build/cpu_check "$w/policy.onnx" "$walk" "$s/policy.onnx" "$step" \
    "$models/jump/policy.onnx" "$jump" \
    "$w/vectors.bin" "$models/jump/vectors.bin" --impact25
