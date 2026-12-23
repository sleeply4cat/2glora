#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
packet=core/esp32s3/components/espdr/packet
cc -O2 -Wall -Wextra -Icore/lora -I"$packet" tests/airtime.c "$packet/iq_frame.c" \
    core/lora/lora_{enc,phy}.c -lm -o "$tmp/airtime"
"$tmp/airtime"

cc -O2 -Wall -Wextra -Icore/lora -Icore/esp32s3/components/espdr/air14 tests/air14_profiles.c \
    core/lora/lora_{enc,phy}.c -lm -o "$tmp/air14"
"$tmp/air14"

air=core/esp32s3/components/espdr/air14
cc -O2 -ffp-contract=off -Icore/lora -I"$air" -I"$air/../protocol" \
    -DESPDR_STANDARD_PHY=1 -DGLORA_PACKET_RADIO=1 -DLORA_RX_MONITOR=1 \
    -DLORA_RX_SPLIT=1 -DLORA_RX_CFO_BRANCH=1 -DLORA_RX_PRECISION=1 -DLORA_RX_Q15=1 \
    -DLORA_FFT_FIXED=2 -DLORA_FFT_AES3=1 -DLORA_SF=7 -DLORA_SPECTRAL_RX=1 \
    -DLORA_DEM_RING_CHIPS=16384u -DLORA_WIDE_INPUT_DIV3=1 \
    tests/air14_packet.c "$air/air14.c" core/lora/lora_{demod,dsp,phy,enc,synth,agc,selftest}.c -lm -o "$tmp/packet"
"$tmp/packet"

for target in host ESP8266 CONFIG_IDF_TARGET_ESP32C3; do
    flags=()
    if [[ $target != host ]]; then flags+=("-D$target"); fi
    cc -O2 -Wall -Wextra -Icore/lora "${flags[@]}" meshcore/tests/freqcal.c core/lora/freqcal.c -lm -o "$tmp/freqcal"
    "$tmp/freqcal"
done
c++ -std=c++17 -Wall -Wextra meshcore/tests/auto_freqcal.cpp -o "$tmp/auto_freqcal"
"$tmp/auto_freqcal"

up=meshcore/upstream
for board in s3 c3 esp8266; do
    args=()
    if [[ $board == s3 ]]; then args=(--s3); fi
    if [[ $board == esp8266 ]]; then args=(--esp8266); fi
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
