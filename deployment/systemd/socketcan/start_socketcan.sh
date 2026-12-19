#!/bin/sh
# 由原服务提供运行目录和退出码 75 的限频重启策略。实际硬件身份与程序摘要由发布时核实。
set -eu
release=$(CDPATH='' cd -- "$(dirname -- "$0")" && pwd -P)
program=$release/jetson_control_socketcan
case "$#:$*" in
    0:) verify_only=0 ;;
    1:--verify-only) verify_only=1 ;;
    *) echo 'Unexpected arguments' >&2; exit 2 ;;
esac
: "${CAN_SERIAL:?missing gs_usb USB serial}"
: "${SOCKETCAN_BINARY_SHA256:?missing verified binary hash}"
case "${HIP_DEV_ID:-}" in
    0|1) ;;
    *) echo 'Missing verified HIP_DEV_ID' >&2; exit 1 ;;
esac
case "$CAN_SERIAL" in
    *[!A-Za-z0-9]*) echo 'Invalid gs_usb serial' >&2; exit 1 ;;
esac
actual=$(sha256sum -- "$program")
if [ "${actual%% *}" != "$SOCKETCAN_BINARY_SHA256" ]; then
    echo 'SocketCAN executable does not match the selected release.' >&2
    exit 1
fi
if [ "${RL_UP_MODE:-jump}" = step ] || [ "${RL_UP_MODE:-jump}" = step-jump ]; then
    : "${STEP3300_SHA256:?missing verified Step engine identity}"
    actual=$(sha256sum -- "$release/step3300.engine")
    if [ "${actual%% *}" != "$STEP3300_SHA256" ]; then
        echo 'Step engine does not match this release.' >&2
        exit 1
    fi
fi
if [ "${RL_UP_MODE:-jump}" = step-jump ]; then
    actual=$(sha256sum -- "$release/policy5500.engine")
    if [ "${actual%% *}" != e62bfb23136609f334de7f0fd0dad75bc2c1358133f6546d96e460c477259711 ]; then
        echo 'Jump engine does not match this release.' >&2
        exit 1
    fi
fi
# D16 的 USB 传输长度必须与实测模块一致。仅检查时不加载模块、不打开设备。
if [ "$verify_only" = 0 ]; then
    : "${RUNTIME_DIRECTORY:?must run under jetson-direct.service}"
    modprobe gs_usb
fi
check_module() {
    test "$(cat /sys/module/gs_usb/parameters/d16_len)" = 20 &&
    test "$(tail -c20 /sys/module/gs_usb/notes/.note.gnu.build-id | od -An -tx1 | tr -d ' \n')" = 'ae315b710a2602e4da709a476bcd4d3a8b7c29ec'
}
if ! check_module; then
    echo 'D16 gs_usb build ID or d16_len mismatch' >&2
    exit 1
fi
if [ "$verify_only" = 1 ]; then
    echo "D16 preflight OK (no device opened): $release"
    exit 0
fi
unset JETSON_DIRECT_USB_RECOVERY
if [ -f "$RUNTIME_DIRECTORY/started" ]; then
    export JETSON_DIRECT_USB_RECOVERY=1
else
    : > "$RUNTIME_DIRECTORY/started"
fi
# 缺设备期间仅写 journal，程序完成角色检查后再创建本次会话目录。
if [ -n "${INVOCATION_ID:-}" ]; then
    case "$INVOCATION_ID" in *[!0-9a-f]*) echo 'Invalid systemd invocation ID' >&2; exit 1 ;; esac
    test "${#INVOCATION_ID}" -eq 32 || exit 1
    logdir=/var/log/jetson-direct/session-$INVOCATION_ID
else
    logdir=$(mktemp -d /var/log/jetson-direct/session-XXXXXX)
    chmod 0750 "$logdir"
    printf 'LOG=%s/control.csv\n' "$logdir"
fi
# step-jump 在 Step 参数之后追加 Jump。保留原有单策略发布的档位。
case "${RL_UP_MODE:-jump}" in
    down) set -- --down-engine "$release/down800.engine" --down-engine-sha256 "${DOWN800_SHA256:?missing verified Down engine identity}" ;;
    down-observe) set -- --down-observe ;;
    step|step-jump) set -- --step-engine "$release/step3300.engine" --step-engine-sha256 "${STEP3300_SHA256:?missing verified Step engine identity}" ;;
    jump) set -- ;;
    *) echo 'Invalid RL_UP_MODE' >&2; exit 2 ;;
esac
if [ "${RL_UP_MODE:-jump}" != step ]; then
    set -- "$@" --jump-engine "$release/policy5500.engine" \
        --jump-engine-sha256 e62bfb23136609f334de7f0fd0dad75bc2c1358133f6546d96e460c477259711
fi
exec "$program" --run "$@" --rc-verified --auto-usb --recover-idle-usb \
    --can-serial "$CAN_SERIAL" --hip-dev-id "$HIP_DEV_ID" --configure-can --cpu 4 --fifo-priority 10 \
    --engine "$release/policy4400.engine" \
    --engine-sha256 bf5ff634476b8b9c3876b9cba188f889795e4a636f502ad66dc3ffce02f38ddc \
    --log "$logdir/control.csv"
