#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/.."
export LD_LIBRARY_PATH="$PWD/platform/rs/usr/lib/x86_64-linux-gnu"
export PYTHONPATH="$PWD/rl-deployment/tools/step_exp02:$PWD/runtime"
export OPENBLAS_NUM_THREADS=1
test "$(id -u)" != 0
test "$(cat /sys/module/gs_usb/parameters/d16_len)" = 20
test "$(cat /sys/module/gs_usb/srcversion)" = 48C59232DCB9E3FC04FD67C
test ! -e /sys/module/gevfilter
test "$(cat /sys/devices/system/cpu/cpu4/topology/thread_siblings_list)" = 4-5
test "$(ulimit -r)" -ge 10
free -m
cat /proc/pressure/memory
taskset -c 8 python3 -u platform/camera_test.py 1020 >results/camera-load.log 2>&1 &
cam=$!
taskset -c 6 python3 -u bench.py >results/bench-load.log 2>&1 &
bench=$!
taskset -c 4 chrt -f 10 build/timer >results/timer-load.log &
timer=$!
sleep 2
ps -o comm,psr,cls,rtprio,rss -p "$timer,$cam,$bench"
wait "$timer"
wait "$bench"
wait "$cam"
cat results/camera-load.log results/timer-load.log
grep -E "100Hz|deadline" results/bench-load.log
free -m
cat /proc/pressure/memory
./check_cpu.sh
