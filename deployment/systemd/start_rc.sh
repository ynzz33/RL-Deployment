#!/bin/sh
# 开机和通信恢复后按当前有效遥控档位执行，左下保持失能。
set -eu
release=$(CDPATH='' cd -- "$(dirname -- "$0")" && pwd -P)
program=$release/jetson_control_live
walk=$release/policy4000.engine
jump=$release/policy5500.engine
sdk=$release/sdk-fast
can_serial=CCAF510254B034A6ABE2514654730054
walk_hash=2362ea24d6dc51bd437be6a95521fc56ee5467ed6f1a5eed68a05375e15e746c
jump_hash=e62bfb23136609f334de7f0fd0dad75bc2c1358133f6546d96e460c477259711
binary_hash=c696f7c954addaab9715e6cd1f4f2832bdfd0b3701834c422fff20a5084b92d1

actual=$(sha256sum -- "$program")
if [ "${actual%% *}" != "$binary_hash" ]; then
    echo 'Verified Jetson direct binary does not match release manifest.' >&2
    exit 1
fi

logdir=$(mktemp -d /var/log/jetson-direct/session-XXXXXX)
chmod 0750 "$logdir"
printf 'LOG=%s/control.csv\n' "$logdir"
# 仅在启动新会话前检查并处理两路同时 USB 超时；运行期间不做复位。
exec /bin/sh "$release/run_live.sh" "$sdk" "$program" --run --rc-verified --recover-idle-usb \
    --can-serial "$can_serial" --auto-usb \
    --engine "$walk" --engine-sha256 "$walk_hash" \
    --jump-engine "$jump" --jump-engine-sha256 "$jump_hash" --log "$logdir/control.csv"
