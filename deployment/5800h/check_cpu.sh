#!/bin/bash
set -eu
cd -- "$(dirname -- "$0")"
build/cpu_step_check rl-deployment/models/step/policy.onnx 4fa0e229934d951b1fe920cb73ad1a810a28f82463979c2836f392effcc20ba9 rl-deployment/models/step/vectors.bin && build/cpu_check rl-deployment/models/walk/policy.onnx 1b102ae3130dec6d07d9f71545416b748158f922f42559d221b541eaff19151f rl-deployment/models/step/policy.onnx 4fa0e229934d951b1fe920cb73ad1a810a28f82463979c2836f392effcc20ba9 rl-deployment/models/jump/policy.onnx e8238486635a4ca61f51fe1c9902c241a957108977ff653f3c484209335b096e rl-deployment/models/walk/vectors.bin rl-deployment/models/jump/vectors.bin
