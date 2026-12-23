#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/.."
test "$(id -un)" = imca
test -f build/libdirect_tensorrt.a
test -f build/libonnxruntime.so.1
flags=(-std=c++17 -O3 -ffp-contract=off -Irl-deployment/src -Irl-deployment/include -Irl-deployment/src/control/portable_board)
g++ "${flags[@]}" platform/vision_check.cpp -fsyntax-only
g++ "${flags[@]}" platform/vision_check.cpp build/libdirect_tensorrt.a build/libonnxruntime.so.1 -Wl,-rpath,'$ORIGIN' -o build/vision_check
bash -n platform/vision_load.sh
sudo systemd-run --wait --pipe --collect --uid=imca -p SupplementaryGroups=dialout \
    -p LimitRTPRIO=10 -p RuntimeMaxSec=75 -p MemoryHigh=1G -p MemoryMax=1536M \
    -p MemorySwapMax=0 -p NoNewPrivileges=yes /bin/bash "$PWD/platform/vision_load.sh"
