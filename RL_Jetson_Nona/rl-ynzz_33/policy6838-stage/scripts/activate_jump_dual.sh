#!/usr/bin/env bash
set -euo pipefail
# H7失能后执行；服务启动只建立通信，实际出力仍由H7许可。
root=/home/imca/rl-ynzz_33
port_id=${1:?pass the CH340 UART4 by-id name}
[[ "$port_id" =~ ^[a-zA-Z0-9_.:-]+$ ]] || { echo 'Invalid serial by-id name' >&2; exit 1; }
test -x "$root/jump-dual-stage/jetson_rl"
test -f "$root/jump5200/policy5200.engine.meta"
test -f "$root/jump-dual-stage/run-jump-dual.sh"
temp=$(mktemp)
trap 'rm -f "$temp"' EXIT
cat > "$temp" <<UNIT
[Service]
ExecStart=
ExecStart=/bin/bash /home/imca/rl-ynzz_33/jump-dual-stage/run-jump-dual.sh $port_id
UNIT
sudo -n install -m 644 "$temp" /etc/systemd/system/jetson-rl-external-4000.service.d/jump-model.conf
sudo -n systemctl daemon-reload
sudo -n systemctl restart jetson-rl-external-4000.service
systemctl is-active jetson-rl-external-4000.service
