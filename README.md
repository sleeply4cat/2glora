# 2glora

LoRa-compatible half-duplex modem for ESP32-S3 and ESP8266 at 2.4 GHz. The modem uses the Wi-Fi radio and processes I/Q samples on the microcontroller. No external LoRa transceiver is required. The two targets share a [packet API](core/lora/packet_radio.h) and support MeshCore Companion, Repeater and KISS.

The radio uses undocumented hardware interfaces. Reception depends on oscillator offset, temperature and interference. Monitor board temperature during continuous operation. Use only frequencies and power levels permitted in your location.

Interoperability is still experimental. In particular, reception from ESP8266 to ESP32-S3 can be unreliable at SF6 or 62.5 kHz. MeshCore delivery and acknowledgements can require retries. A successful build does not establish link reliability.

## Download firmware

Open a successful [Firmware run](https://github.com/sleeply4cat/2glora/actions/workflows/firmware.yml) and download individual `.bin` files from Artifacts. Filenames include the board, PlatformIO environment, commit and flash offset. ESP8266 uses one image at `0x0`. For a fresh ESP32-S3 installation, use the bootloader at `0x0`, partition table at `0x8000` and application at `0x10000` from the same environment and run.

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

For the standalone S3 SDK firmware or the ESP8266 relay, use these commands after installing PlatformIO. These targets do not require MeshCore.

```sh
core/esp32s3/pio.sh run -e esp32-s3
.venv/bin/pio run -d core/esp8266/modem -e relay
```

Images are written under the corresponding project's `.pio/build/<environment>/`. On ESP32-S3, the application image requires the matching bootloader and partition table. Use PlatformIO's upload target with the appropriate project, environment and explicit serial port. Building alone does not flash a board.

## Radio profiles

MeshCore defaults to 2447 MHz, 125 kHz, SF7 and CR 4/5. Supported bandwidths are 62.5, 125 and 203.125 kHz, with SF6–8 and CR 4/5–4/8. KISS, Companion and Repeater use the same 32-symbol preamble. The modem tracks carrier offset and sampling clock drift separately within each packet and keeps the configured center frequency. Nominal power settings are model dependent. Use USB Serial/JTAG on ESP32-S3 and 115200 baud on ESP8266.

## Credits

The [S3 radio component](core/esp32s3/components/espdr/) includes modified portions of h0m3us3r/eSpDR and jochenhammes/esp32-sdr-trx at revision `6de35a5138c8f6d7bf6af2b6c8dd0c99342e72f0`. See the original [notice](core/esp32s3/components/espdr/NOTICE) and [0BSD license](core/esp32s3/components/espdr/LICENSE). The optimized FFT incorporates [Espressif ESP-DSP](core/esp32s3/components/lora_modem/LICENSE.esp-dsp). The MeshCore port includes [MeshCore](meshcore/LICENSE-MeshCore.txt) patches and uses [Ed25519](meshcore/kiss/LICENSE-Ed25519.txt). Vendor PHY libraries are supplied by the build frameworks.
