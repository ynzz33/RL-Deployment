#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/.."
umask 027
export PYTHONPATH="$PWD/runtime" OPENBLAS_NUM_THREADS=1 LC_ALL=C
export LD_LIBRARY_PATH="$PWD/platform/rs/usr/lib/x86_64-linux-gnu"
test "$(id -un)" = imca
test "$(ulimit -r)" -ge 10
rc=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0
session="$PWD/results/session-${INVOCATION_ID:?}"
mkdir "$session" "$session/d430"
export RL2027_STARTUP_LOG="$session/startup.log"
note() {
    printf '%s %s\n' "$(date -Is)" "$*" | tee -a "$RL2027_STARTUP_LOG"
    sync -d "$RL2027_STARTUP_LOG"
}
trap 'status=$?; if (( status != 0 )); then note "launcher failed status=$status line=$LINENO"; fi' EXIT
note 'Waiting for D16, DR16, IMU and D430'
sync "$session" "$PWD/results"
# 冷启动可能早于 USB 枚举。这里只等设备节点，后续仍核对驱动、身份和接口状态。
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
if pgrep -f '^([^ ]*/)?(jetson_control_socketcan|prearm_once|off_check)( |$)' >/dev/null;then exit 2;fi
for i in can0 can1; do
    test "$(cat /sys/class/net/$i/device/../serial)" = "$serial"
done
# 服务热重启可留下已配置的空闲接口。拒绝并发发送，主程序仍逐口校验身份、模式和速率。
if [[ $(cat /sys/class/net/can0/operstate) != down || $(cat /sys/class/net/can1/operstate) != down ]]; then
    tx=$(cat /sys/class/net/can{0,1}/statistics/tx_packets)
    sleep 1
    test "$tx" = "$(cat /sys/class/net/can{0,1}/statistics/tx_packets)"
fi
program="$PWD/build/jetson_control_socketcan"
models="$PWD/rl-deployment/models"
walk=5941c68957d1cfc90127615bb2c2a64c121373288ccef815093ef459d6411279
step=a7cfea82fbf41192d423f3ecea3c566d8f556dd1f966c20846a4cef957113702
jump=95216e125954c3c897c856f21d1895fe16e80b852c6ceb7b97f01bb700422f86
walk_path="$models/20261230_walk_mixed_200mm_model8300_v3/policy.onnx"
step_path="$models/20261230_aa_v20_impact25_d430_g036/policy.onnx"
program_sha256=$(<platform/controller.sha256)
[[ $program_sha256 =~ ^[0-9a-f]{64}$ ]]
sha256sum -c <<EOF
$program_sha256  $program
$walk  $walk_path
$step  $step_path
$jump  $models/SM4500_AUTO_Jetson_FP32/policy.onnx
EOF
note 'Device identity and hashes OK; starting D430'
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
kill -0 "$camera"
note 'D430 ready; controller checks fresh RC, IMU, wheels and disabled hips'
note 'Waiting for DR16 left DOWN with sticks and dial centered for 1s'
build/dr16_monitor "$rc" --wait-down
note 'DR16 down and centered; starting controller'
exec "$program" --run --rc-verified --auto-usb --can-serial "$serial" --hip-dev-id 0 --configure-can --cpu 4 --fifo-priority 10 \
    --engine "$walk_path" --engine-sha256 "$walk" \
    --step-engine "$step_path" --step-engine-sha256 "$step" \
    --aa-v20-depth "$tmp/latest" --exp02-age-ms 100 \
    --sm4500-jump --jump-engine "$models/SM4500_AUTO_Jetson_FP32/policy.onnx" --jump-engine-sha256 "$jump" \
    --log "$session/control.csv" \
    --lqr14-normal --lqr14-shadow-bank "$PWD/rl-deployment/out/lqr14/joint/joint14.bin" \
    --lqr14-shadow-log "$session/lqr14-joint.csv"
