#!/bin/sh
set -eu
if [ "$#" -lt 3 ]; then
    echo "Usage: run_live.sh fast_sdk_directory jetson_control_live [program options...]" >&2
    exit 2
fi
sdk_directory=$1
program=$2
shift 2
sdk_path=$(realpath "$sdk_directory/libdm_device.so")
expected=bda78bde188321a4cff4f55eb6defaff51a116bfbd81d741f8ab5811aa178ca6
actual=$(sha256sum -- "$sdk_path")
actual=${actual%% *}
if [ "$actual" != "$expected" ]; then
    echo "The selected SDK is not the verified 100us ARM64 copy" >&2
    exit 1
fi
sdk_directory=$(dirname "$sdk_path")
export LD_LIBRARY_PATH="$sdk_directory${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
exec "$program" "$@"
