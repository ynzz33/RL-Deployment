#!/bin/sh
# 只启动正式遥控入口。开机后仍由新收到的 DOWN 档建立退出/投入基线。
set -eu
release=$(CDPATH='' cd -- "$(dirname -- "$0")" && pwd -P)
program=$release/jetson_control_live
walk=$release/policy4000.engine
jump=$release/policy5500.engine
sdk=$release/sdk-fast
imu=/dev/serial/by-path/platform-3610000.usb-usb-0:2.1.3:1.0-port0
rc=/dev/serial/by-path/platform-3610000.usb-usb-0:2.1.1:1.0-port0
can=/dev/serial/by-path/platform-3610000.usb-usb-0:2.1.2:1.3
can_serial=CCAF510254B034A6ABE2514654730054
walk_hash=2362ea24d6dc51bd437be6a95521fc56ee5467ed6f1a5eed68a05375e15e746c
jump_hash=e62bfb23136609f334de7f0fd0dad75bc2c1358133f6546d96e460c477259711
binary_hash=054639b68a6d9c46f70a5d4ac1e824c9bbe097f3ec8a29c946d17815636bdeb9

actual=$(sha256sum -- "$program")
if [ "${actual%% *}" != "$binary_hash" ]; then
    echo 'Verified Jetson direct binary does not match release manifest.' >&2
    exit 1
fi

# 开机枚举完成前不打开端口。等待只影响启动，不给运行中的控制加时限。
attempt=0
while [ ! -c "$imu" ] || [ ! -c "$rc" ] || [ ! -c "$can" ]; do
    attempt=$((attempt + 1))
    if [ "$attempt" -ge 30 ]; then
        echo 'IMU, RC or CAN device did not appear within the boot wait.' >&2
        exit 1
    fi
    sleep 1
done

logdir=$(mktemp -d /var/log/jetson-direct/session-XXXXXX)
chmod 0750 "$logdir"
printf 'LOG=%s/control.csv\n' "$logdir"
# 仅在启动新会话前检查并处理两路同时 USB 超时；运行期间不做复位。
exec /bin/sh "$release/run_live.sh" "$sdk" "$program" --run --rc-verified --recover-idle-usb \
    --can-serial "$can_serial" --imu "$imu" --rc "$rc" \
    --engine "$walk" --engine-sha256 "$walk_hash" \
    --jump-engine "$jump" --jump-engine-sha256 "$jump_hash" --log "$logdir/control.csv"
