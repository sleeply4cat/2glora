#!/usr/bin/env bash
# images.sh {s3|c3|esp8266} ROLE OUTPUT or images.sh verify OUTPUT
set -euo pipefail
port=$(cd "$(dirname "$0")/.." && pwd)
if [[ $1 == verify ]]; then
    cd "${2:?output directory required}"
    images=()
    for role in companion repeater kiss; do
        images+=("mc-$role-esp8266.bin")
        for board in s3 c3; do
            images+=("mc-$role-$board-merged.bin" "mc-$role-$board-0x10000.bin")
        done
    done
    for image in "${images[@]}"; do
        test -s "$image" || { echo "Missing $image" >&2; exit 1; }
    done
    files=(*.bin)
    test "${#files[@]}" -eq "${#images[@]}" || { echo "Unexpected image" >&2; exit 1; }
    # The ESP image header stores the little-endian chip ID at byte 12.
    for board in s3 c3; do
        case "$board" in s3) chip=0900 ;; c3) chip=0500 ;; esac
        for role in companion repeater kiss; do
            base="mc-$role-$board"
            for file in "$base-merged.bin" "$base-0x10000.bin"; do
                id=$(od -An -tx1 -j12 -N2 "$file" | tr -d '[:space:]')
                [[ "$id" == "$chip" ]] || { echo "Wrong chip in $file" >&2; exit 1; }
            done
            cmp -i 65536:0 "$base-merged.bin" "$base-0x10000.bin"
        done
    done
    sha256sum *.bin > SHA256SUMS
    sha256sum -c SHA256SUMS
    exit
fi

board=$1
role=$2
out=${3:?output directory required}
case $role in companion|repeater|kiss) ;; *) exit 2 ;; esac
mkdir -p "$out"
image="$out/mc-$role-$board"
case $board in
    s3|c3)
        target=mc-$role
        if [[ $board == c3 ]]; then target=c3-$role; fi
        src="$port/.pio/build/$target"
        grep -qx '#define CONFIG_BOOTLOADER_LOG_LEVEL 0' "$src/bootloader/config/sdkconfig.h"
        "${ESPTOOL_PYTHON:-$port/../.venv/bin/python}" -m esptool --chip "esp32$board" merge-bin \
            --flash-mode dio --flash-freq 40m --flash-size 4MB \
            -o "$image-merged.bin" 0x0 "$src/bootloader.bin" \
            0x8000 "$src/partitions.bin" 0x10000 "$src/firmware.bin"
        cp "$src/firmware.bin" "$image-0x10000.bin"
        cmp -i 65536:0 "$image-merged.bin" "$image-0x10000.bin"
        ;;
    esp8266)
        target=mc-$role
        if [[ $role == kiss ]]; then target=kiss-iq; fi
        cp "$port/variants/2glora_8266/.pio/build/$target/firmware.bin" "$image.bin"
        ;;
    *) exit 2 ;;
esac
