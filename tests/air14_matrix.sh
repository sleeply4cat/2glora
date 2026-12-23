#!/usr/bin/env bash
# The SDK has three runtime profiles. Build each specialization on the host.
set -euo pipefail
cd "$(dirname "$0")/.."
export AIR14_OUT=${AIR14_OUT:-build/air14_matrix}
mkdir -p "$AIR14_OUT"
l=core/lora
a=core/esp32s3/components/espdr/air14
pids=()
for sf in 6 7 8; do
    gcc -O3 -ffp-contract=off -std=gnu11 -Wall -I"$l" -I"$a" -I"$a/../protocol" -I"$a/../packet" \
        -DLORA_STREAM_CONJ=1 -DLORA_FFT_AES3=1 -DESPDR_STANDARD_PHY=1 \
        -DLORA_RX_SPLIT=1 -DLORA_RX_CFO_BRANCH=1 -DLORA_RX_PRECISION=1 \
        -DLORA_RX_Q15=1 -DLORA_FFT_FIXED=2 -DLORA_SF="$sf" -DLORA_SPECTRAL_RX=1 \
        -DLORA_DEM_RING_CHIPS=16384u -DLORA_DEM_RING_RAM_BYTES=65536u -DLORA_WIDE_INPUT_DIV3=1 \
        tests/air14_matrix.c "$l"/lora_{demod,dsp,phy,enc,agc}.c "$a/air14.c" "$a/../packet/iq_frame.c" \
        -lm -o "$AIR14_OUT/rx-$sf" &
    pids+=("$!")
done
for pid in "${pids[@]}"; do wait "$pid"; done
python3 tests/air14_matrix.py "${1:-full}" 4 8 32
