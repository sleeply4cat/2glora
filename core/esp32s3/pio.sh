#!/bin/bash
set -eu
HERE=$(cd "$(dirname "$0")" && pwd -P)
cd "$HERE"
export PLATFORMIO_CORE_DIR="${CORE:-$HOME/.cache/2glora-s3sdk-pio}"
if [ -d .pio/build ]; then
    touch CMakeLists.txt
    find .pio/build -maxdepth 2 -name sections.ld -delete
fi
exec "${PIO:-$HERE/../../.venv/bin/pio}" "$@"
