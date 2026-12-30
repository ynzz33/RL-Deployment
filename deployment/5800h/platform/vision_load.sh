#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/.."
export LC_ALL=C PYTHONPATH="$PWD/runtime" OPENBLAS_NUM_THREADS=1
export LD_LIBRARY_PATH="$PWD/platform/rs/usr/lib/x86_64-linux-gnu"
test "$(id -un)" = imca
test "$(ulimit -r)" -ge 10
test "$(cat /sys/module/gs_usb/parameters/d16_len)" = 20
for i in can0 can1;do test "$(cat /sys/class/net/$i/operstate)" = down; done
if pgrep -f '^([^ ]*/)?jetson_control_socketcan( |$)' >/dev/null; then exit 2;fi
imu=/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_1e2f3af252cdf011921e81c5e9520995-if00-port0
rc=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0
test -r "$imu" && test -r "$rc" || exit 3
tmp=$(mktemp -d /dev/shm/rl2027.XXXXXX)
mkdir "$tmp/d430"
taskset -c 8 python3 -u rl-deployment/tools/step_exp02/step_record.py "$tmp" --controller-pid $$ --publish "$tmp/latest" >results/depth-producer.log 2>&1 &
producer=$!
cleanup() {
    kill -TERM "$producer" 2>/dev/null || true
    wait "$producer" || true
    rm -f "$tmp/latest"
    rmdir "$tmp/d430" "$tmp" || true
}
trap cleanup EXIT
for ((i=0;i<120;i++));do
    test -e "$tmp/latest" && break
    kill -0 "$producer" || exit 4
    sleep .1
done
test -s "$tmp/latest"
taskset -c 10,12 build/dual_serial_monitor "$imu" "$rc" 32 >results/serial-load.log 2>&1 &
serial=$!
taskset -c 4 chrt -f 10 build/timer >results/timer-vision.log &
timer=$!
taskset -c 6 build/vision_check rl-deployment/models/20261230_aa_v20_impact25_d430_g036/policy.onnx "$tmp/latest" >results/vision-load.log 2>&1 &
vision=$!
sleep 3
ps -o comm,psr,cls,rtprio,rss -p "$producer,$serial,$timer,$vision"
free -m
cat /proc/pressure/memory
status=0
for pid in "$timer" "$serial" "$vision";do wait "$pid" || status=1;done
cat results/{serial-load,timer-vision,vision-load}.log
cat /proc/pressure/memory
exit "$status"
