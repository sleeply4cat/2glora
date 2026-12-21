# 2glora

LoRa-compatible half-duplex modem for ESP32-S3 and ESP8266 at 2.4 GHz. The modem uses the Wi-Fi radio and processes I/Q samples on the microcontroller. No external LoRa transceiver is required. The two targets share a [packet API](core/lora/packet_radio.h) and support MeshCore Companion, Repeater and KISS.

The radio uses undocumented hardware interfaces. Reception depends on oscillator offset, temperature and interference. Monitor board temperature during continuous operation. Use only frequencies and power levels permitted in your location.

Interoperability is still experimental. In particular, reception from ESP8266 to ESP32-S3 can be unreliable at SF6 or 62.5 kHz. MeshCore delivery and acknowledgements can require retries. A successful build does not establish link reliability.

An [experimental ESP32-C3 port](core/esp32c3/README.md) includes a standalone packet console and all three MeshCore roles. Build it locally with native USB Serial/JTAG.

The default ESP32-S3 SDK and MeshCore builds use [AIR14](core/esp32s3/AIR14.md) for CRC-protected reception on boards with 2 MiB of quad PSRAM. Companion and Repeater report the active receiver via `get radio.backend`. Separate streaming builds are available for boards without PSRAM. ESP32-C3 and ESP8266 retain their original receivers.

## Download firmware

Download individual binaries from the [nightly prerelease](https://github.com/sleeply4cat/2glora/releases/tag/nightly), updated after successful builds of `master`. Tags matching `v*` publish separate [versioned releases](https://github.com/sleeply4cat/2glora/releases). To verify a nightly download on Linux, save the binary and [`SHA256SUMS`](https://github.com/sleeply4cat/2glora/releases/download/nightly/SHA256SUMS) in the same directory and run `sha256sum --ignore-missing -c SHA256SUMS`.

| MeshCore | ESP32-S3 first install | ESP32-S3 update | ESP8266 |
| --- | --- | --- | --- |
| Companion | [`mc-companion-s3-merged.bin`](https://github.com/sleeply4cat/2glora/releases/download/nightly/mc-companion-s3-merged.bin) | [`mc-companion-s3-0x10000.bin`](https://github.com/sleeply4cat/2glora/releases/download/nightly/mc-companion-s3-0x10000.bin) | [`mc-companion-esp8266.bin`](https://github.com/sleeply4cat/2glora/releases/download/nightly/mc-companion-esp8266.bin) |
| Repeater | [`mc-repeater-s3-merged.bin`](https://github.com/sleeply4cat/2glora/releases/download/nightly/mc-repeater-s3-merged.bin) | [`mc-repeater-s3-0x10000.bin`](https://github.com/sleeply4cat/2glora/releases/download/nightly/mc-repeater-s3-0x10000.bin) | [`mc-repeater-esp8266.bin`](https://github.com/sleeply4cat/2glora/releases/download/nightly/mc-repeater-esp8266.bin) |
| KISS | [`mc-kiss-s3-merged.bin`](https://github.com/sleeply4cat/2glora/releases/download/nightly/mc-kiss-s3-merged.bin) | [`mc-kiss-s3-0x10000.bin`](https://github.com/sleeply4cat/2glora/releases/download/nightly/mc-kiss-s3-0x10000.bin) | [`mc-kiss-esp8266.bin`](https://github.com/sleeply4cat/2glora/releases/download/nightly/mc-kiss-esp8266.bin) |

- **ESP8266** — Flash the image for your role at `0x0`.
- **ESP32-S3, first installation** — Flash `-merged.bin` at `0x0`. This erases NVS. MeshCore Flasher uses the exact `-merged.bin` suffix to select the address.
- **ESP32-S3, update** — If the partition layout is unchanged, flash the matching `-0x10000.bin` at `0x10000` without erasing flash to preserve settings and device identity.

## Build from a fresh clone

Use Linux, Git, GNU patch, Bash and Python 3.13 with venv. Run these commands in the repository root. PlatformIO downloads the board packages on the first build. The ESP32-S3 toolchain uses a separate PlatformIO installation directory.

```sh
python3.13 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
bash meshcore/tools/bootstrap.sh
meshcore/pio.sh run -e mc-companion -e mc-repeater -e mc-kiss
.venv/bin/pio run -d meshcore/variants/2glora_8266 -e mc-companion -e mc-repeater -e kiss-iq
```

The bootstrap script initializes the pinned MeshCore submodule and installs Crypto 0.4.0. Patches are applied to build copies. To restore the pinned upstream version after updating the parent checkout, run `git submodule update --init -- meshcore/upstream` with a clean submodule.

CI also checks two development targets without publishing them. The ESP32-S3 SDK firmware uses its own command protocol and partition layout. The ESP8266 relay forwards raw packets under serial control. Neither runs MeshCore.

```sh
core/esp32s3/pio.sh run -e esp32-s3
.venv/bin/pio run -d core/esp8266/modem -e relay
```

Images are written under the corresponding project's `.pio/build/<environment>/`. On ESP32-S3, the application image requires the matching bootloader and partition table. Use PlatformIO's upload target with the appropriate project, environment and explicit serial port. Building alone does not flash a board.

## Radio profiles

MeshCore defaults to 2447 MHz, 125 kHz, SF7 and CR 4/5. Supported bandwidths are 62.5, 125 and 203.125 kHz, with SF6–8 and CR 4/5–4/8. KISS, Companion and Repeater use the same 32-symbol preamble. The modem tracks carrier offset and sampling clock drift separately within each packet and keeps the configured center frequency. Nominal power settings are model dependent. Use USB Serial/JTAG on ESP32-S3 and 115200 baud on ESP8266.

## Credits

The [S3 radio component](core/esp32s3/components/espdr/) includes modified portions of h0m3us3r/eSpDR and jochenhammes/esp32-sdr-trx at revision `6de35a5138c8f6d7bf6af2b6c8dd0c99342e72f0`. See the original [notice](core/esp32s3/components/espdr/NOTICE) and [0BSD license](core/esp32s3/components/espdr/LICENSE). The optimized FFT incorporates [Espressif ESP-DSP](core/esp32s3/components/lora_modem/LICENSE.esp-dsp). The MeshCore port includes [MeshCore](meshcore/LICENSE-MeshCore.txt) patches and uses [Ed25519](meshcore/kiss/LICENSE-Ed25519.txt). Vendor PHY libraries are supplied by the build frameworks.

## Source layout and checks

- [core/lora](core/lora/) defines the shared packet interface, radio profiles and LoRa codec.
- [core/esp32s3/components](core/esp32s3/components/) and [core/esp8266/modem/src](core/esp8266/modem/src/) implement the radio. The standalone SDK commands and ESP8266 relay commands live in [main](core/esp32s3/main/) and [relay](core/esp8266/modem/relay/).
- [meshcore/upstream](meshcore/upstream) pins the upstream revision. The [patches](meshcore/patches/) apply to temporary copies. Board integration lives under [variants](meshcore/variants/).

After bootstrap, run `tests/check.sh` with a host C/C++ compiler to verify airtime, apply the patches for both boards and run the upstream KISS tests before and after patching. To package all six roles after building them, use the same script as CI.

```sh
.venv/bin/python -m pip install esptool==5.7.0
for board in s3 esp8266; do
    for role in companion repeater kiss; do
        meshcore/tools/images.sh "$board" "$role" build/images
    done
done
meshcore/tools/images.sh verify build/images
```
