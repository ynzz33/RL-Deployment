#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/.."
if [[ "$(id -un)" != imca ]]; then exit 1; fi
# Only grant RT scheduling for this transient unprivileged test.
sudo systemd-run --wait --pipe --collect --uid=imca --property=LimitRTPRIO=10 \
    --property=RuntimeMaxSec=75 --property=MemoryHigh=1G --property=MemoryMax=1536M \
    --property=MemorySwapMax=0 --property=NoNewPrivileges=yes \
    /bin/bash "$PWD/platform/check_platform.sh"
