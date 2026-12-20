#!/bin/bash
set -eu
cd "$(dirname "$0")"
export PLATFORMIO_CORE_DIR="${PLATFORMIO_CORE_DIR:-$HOME/.cache/2glora-s3sdk-pio}"
exec "${PIO:-../.venv/bin/pio}" "$@"
