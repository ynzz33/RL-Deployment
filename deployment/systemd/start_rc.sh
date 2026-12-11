#!/bin/sh
# 开机和通信恢复后按当前有效遥控档位执行，左下保持失能。
set -eu
release=$(CDPATH='' cd -- "$(dirname -- "$0")" && pwd -P)
program=$release/jetson_control_live
walk=$release/policy4400.engine
jump=$release/policy5500.engine
sdk=$release/sdk-fast
can_serial=CCAF510254B034A6ABE2514654730054
walk_hash=bf5ff634476b8b9c3876b9cba188f889795e4a636f502ad66dc3ffce02f38ddc
jump_hash=e62bfb23136609f334de7f0fd0dad75bc2c1358133f6546d96e460c477259711
binary_hash=70a94a2aba49242ee4611184065dbc07e2d7e24cccafbc90a00686b26ae61951

actual=$(sha256sum -- "$program")
if [ "${actual%% *}" != "$binary_hash" ]; then
    echo 'Verified Jetson direct binary does not match release manifest.' >&2
    exit 1
fi

# systemd 仅在同一轮重启期间保留运行目录。恢复时不继承旧会话的出力许可。
unset JETSON_DIRECT_USB_RECOVERY
if [ -n "${RUNTIME_DIRECTORY:-}" ]; then
    if [ -f "$RUNTIME_DIRECTORY/started" ]; then
        export JETSON_DIRECT_USB_RECOVERY=1
    else
        : > "$RUNTIME_DIRECTORY/started"
    fi
fi

logdir=$(mktemp -d /var/log/jetson-direct/session-XXXXXX)
chmod 0750 "$logdir"
printf 'LOG=%s/control.csv\n' "$logdir"
# 仅在启动新会话前检查并处理两路同时 USB 超时；运行期间不做复位。
exec /bin/sh "$release/run_live.sh" "$sdk" "$program" --run --rc-verified --recover-idle-usb \
    --can-serial "$can_serial" --auto-usb \
    --engine "$walk" --engine-sha256 "$walk_hash" \
    --jump-engine "$jump" --jump-engine-sha256 "$jump_hash" --log "$logdir/control.csv"
