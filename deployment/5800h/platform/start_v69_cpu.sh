#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/.."
umask 027
export PYTHONPATH="$PWD/runtime" OPENBLAS_NUM_THREADS=1 LC_ALL=C
export LD_LIBRARY_PATH="$PWD/platform/rs/usr/lib/x86_64-linux-gnu"
test "$(id -un)" = imca
test "$(ulimit -r)" -ge 10
rc=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0
# 冷启动可能早于 USB 枚举。这里只等设备节点，后续仍核对驱动、身份和接口状态。
echo 'Waiting for D16, DR16, IMU and D430'
until [[ -e /sys/class/net/can0/device/../serial && -e /sys/class/net/can1/device/../serial && -c "$rc" ]] &&
      compgen -G '/dev/serial/by-id/usb-Silicon_Labs_CP2102N*' >/dev/null &&
      compgen -G '/dev/v4l/by-id/*Depth_Camera_430*video-index0' >/dev/null; do
    sleep 1
done
test "$(cat /sys/module/gs_usb/srcversion)" = 48C59232DCB9E3FC04FD67C
test "$(cat /sys/module/gs_usb/parameters/d16_len)" = 20
test ! -e /sys/module/gevfilter
serial=CCAF510254B034A6ABE2514654730054
test "$(cat /sys/class/net/can0/dev_id)" = 0x0
test "$(cat /sys/class/net/can1/dev_id)" = 0x1
for i in can0 can1; do
    test "$(cat /sys/class/net/$i/device/../serial)" = "$serial"
    test "$(cat /sys/class/net/$i/operstate)" = down
done
if pgrep -f '^([^ ]*/)?(jetson_control_socketcan|prearm_once|off_check)( |$)' >/dev/null;then exit 2;fi
program="$PWD/build/jetson_control_socketcan"
models="$PWD/rl-deployment/models"
walk=1b102ae3130dec6d07d9f71545416b748158f922f42559d221b541eaff19151f
step=4fa0e229934d951b1fe920cb73ad1a810a28f82463979c2836f392effcc20ba9
jump=e8238486635a4ca61f51fe1c9902c241a957108977ff653f3c484209335b096e
program_sha256=$(<platform/controller.sha256)
[[ $program_sha256 =~ ^[0-9a-f]{64}$ ]]
sha256sum -c <<EOF
$program_sha256  $program
$walk  $models/walk/policy.onnx
$step  $models/step/policy.onnx
$jump  $models/jump/policy.onnx
EOF
session="$PWD/results/session-${INVOCATION_ID:?}"
mkdir "$session" "$session/d430"
tmp=$(mktemp -d /dev/shm/rl2027.XXXXXX)
echo "session=$session depth=$tmp/latest"
taskset -c 8 python3 -u rl-deployment/tools/step_exp02/step_record.py "$session" --controller-pid $$ --publish "$tmp/latest" &
camera=$!
for ((i=0;i<120;i++));do
    test -s "$tmp/latest" && break
    kill -0 "$camera" || exit 4
    sleep .1
done
test -s "$tmp/latest"
echo 'Waiting for RC double DOWN'
while :; do
    kill -0 "$camera"
    status=0
    timeout -k 1 2 build/dr16_monitor "$rc" >"$session/preflight-rc.txt" || status=$?
    test "$status" = 124
    if awk '/ s1=/{n++; if(!/ s1=2 s2=2 /)bad=1} /50ms/{bad=1} END{exit (bad || n<2)}' "$session/preflight-rc.txt"; then
        break
    fi
done
kill -0 "$camera"
test -s "$tmp/latest"
echo 'RC verified double DOWN'
exec "$program" --run --rc-verified --auto-usb --can-serial "$serial" --hip-dev-id 0 --configure-can --cpu 4 --fifo-priority 10 \
    --engine "$models/walk/policy.onnx" --engine-sha256 "$walk" \
    --step-engine "$models/step/policy.onnx" --step-engine-sha256 "$step" \
    --aa-v20-depth "$tmp/latest" --exp02-age-ms 100 \
    --jump-engine "$models/jump/policy.onnx" --jump-engine-sha256 "$jump" \
    --log "$session/control.csv" \
    --lqr14-normal --lqr14-shadow-bank "$PWD/rl-deployment/out/lqr14/joint/joint14.bin" \
    --lqr14-shadow-log "$session/lqr14-joint.csv"
