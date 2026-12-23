#!/usr/bin/env bash
# Hold only acquisition while the producer, FFT and AIR14 archive keep up.
# Use a private build so no delay hook is present in firmware or normal tests.
set -euo pipefail
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
l=core/lora
a=core/esp32s3/components/espdr/air14
python3 - "$l/lora_demod.c" "$tmp/delayed.c" <<'PY'
from pathlib import Path
import sys

src = Path(sys.argv[1]).read_text()
entry = "static RX_APP_CODE int run_ready_decoder(enum pump_mode mode)\n{"
if src.count(entry) != 1:
    raise RuntimeError("Cannot instrument the decoder")
Path(sys.argv[2]).write_text(src.replace(entry, entry + "\n    if (dm.write_abs < 24000u) return 0;"))
PY
gcc -O2 -ffp-contract=off -std=gnu11 -Wall -I"$l" -I"$a" -I"$a/../protocol" -I"$a/../packet" \
    -DLORA_STREAM_CONJ=1 -DLORA_FFT_AES3=1 -DESPDR_STANDARD_PHY=1 \
    -DLORA_RX_SPLIT=1 -DLORA_RX_CFO_BRANCH=1 -DLORA_RX_PRECISION=1 \
    -DLORA_RX_Q15=1 -DLORA_FFT_FIXED=2 -DLORA_SF=8 -DLORA_SPECTRAL_RX=1 \
    -DLORA_DEM_RING_CHIPS=16384u -DLORA_DEM_RING_RAM_BYTES=65536u -DLORA_WIDE_INPUT_DIV3=1 \
    tests/air14_matrix.c "$tmp/delayed.c" "$l"/lora_{dsp,phy,enc,agc}.c "$a/air14.c" "$a/../packet/iq_frame.c" \
    -lm -o "$tmp/rx-8"
for pre in 4 8 32; do
    for cr in 1 2 3 4; do
        for n in 64 193 255; do
            echo "8 203125 $cr $pre $n $((56013562 + n * pre + cr)) 0 0"
        done
    done
done | "$tmp/rx-8" noise 0 | awk '
    NF != 21 || $9 != 1 || $10 || $11 || $12 || $13 || $18 != 1 {print "FAIL", $0; bad++}
    END {print NR - bad, "passed out of", NR; exit (bad || NR != 36)}'
