#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
packet=core/esp32s3/components/espdr/packet
cc -O2 -Wall -Wextra -Icore/lora -I"$packet" tests/airtime.c "$packet/iq_frame.c" \
    core/lora/lora_{enc,phy}.c -lm -o "$tmp/airtime"
"$tmp/airtime"

up=meshcore/upstream
for board in s3 esp8266; do
    args=()
    if [[ $board == esp8266 ]]; then args+=(--esp8266); fi
    python3 meshcore/tools/prepare_roles.py "$up" "$tmp/$board/roles" "${args[@]}"
    python3 meshcore/kiss/prepare.py "$tmp/$board/kiss" "${args[@]}"
done
"${PIO:-.venv/bin/pio}" test -d "$up" -e native_kiss_modem
# Exercise the same upstream suite with the port's patched KISS sources.
c++ -std=c++17 -pthread -I"$up/test/mocks" -I"$up/src" -I"$tmp/s3/kiss" \
    -I"$up/.pio/libdeps/native_kiss_modem/googletest/googletest/include" \
    "$tmp/s3/kiss/KissModem.cpp" "$up"/test/test_kiss_modem/*.cpp \
    "$up"/.pio/build/native_kiss_modem/lib*/libgoogletest.a -o "$tmp/kiss"
"$tmp/kiss"
