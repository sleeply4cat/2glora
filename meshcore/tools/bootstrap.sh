#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."

if [[ ! -e upstream/.git ]]; then
    if [[ -n ${MESHCORE_SOURCE:-} ]]; then
        git submodule init -- upstream
        git -c protocol.file.allow=always -c "submodule.meshcore/upstream.url=$MESHCORE_SOURCE" submodule update --init -- upstream
    else
        git submodule update --init -- upstream
    fi
fi
PYTHONPATH=tools python3 -c 'from prepare_roles import check_revision, PORT; check_revision(PORT / "upstream")'

mkdir -p deps
./pio.sh pkg install --global --storage-dir "$PWD/deps" --library rweather/Crypto@0.4.0 \
    --no-save --skip-dependencies
