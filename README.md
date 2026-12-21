# 2glora

A 2.4 GHz LoRa modem for MeshCore Companion, Repeater and KISS. It uses the chip’s Wi-Fi radio. No external transceiver is required.

[Latest release](https://github.com/sleeply4cat/2glora/releases/latest) · [Nightly](https://github.com/sleeply4cat/2glora/releases/tag/nightly) · [Build from source](BUILD.md)

## Boards

| Board | Receiver and connection | Received SNR at SF7 / 125 kHz |
| --- | --- | ---: |
| ESP32-S3 | [AIR14](core/esp32s3/AIR14.md) with 2 MiB quad PSRAM. Use the stream build without PSRAM. USB Serial/JTAG. | −2 to +11.75 dB |
| ESP8266 | Streaming receiver. UART at 115200 baud. | −12 to +7.5 dB |
| [ESP32-C3](core/esp32c3/README.md) | Experimental. Build from source. USB Serial/JTAG. | −7.6 to +10.9 dB |

SNR ranges cover packets received correctly in separate 2447 MHz bench tests (90 on S3, 63 on ESP8266, 180 on C3). Transmit power and antenna placement varied. These ranges do not establish receiver sensitivity. The table uses the ESP8266 scale for C3. At SF7, convert the C3 console value with `snr_q2 / 4 − 21.07` dB to remove FFT gain.

## Radio

Default settings are 2447 MHz, 125 kHz, SF7, CR 4/5 and a 32-symbol preamble. All boards support SF6–8, CR 4/5–4/8 and bandwidths of 62.5, 125 and 203.125 kHz.

ESP8266 to S3 links can lose packets at SF6 or 62.5 kHz. For continuous operation, provide cooling. Temperature readings do not stop the radio. Observe local frequency and power limits.

## Flashing

Download the image for your board and role. Check it against `SHA256SUMS` from the same release.

| Board | File | Address |
| --- | --- | --- |
| ESP32-S3, first install | `*-s3-merged.bin` | `0x0` (erases NVS) |
| ESP32-S3, update | `*-s3-0x10000.bin` | `0x10000` |
| ESP8266 | `*-esp8266.bin` | `0x0` |

For S3 updates, keep the same partition layout and skip flash erase to preserve settings and identity. MeshCore Flasher uses the `-merged.bin` suffix to select the address.

## Credits

The [S3 radio component](core/esp32s3/components/espdr/) includes modified portions of h0m3us3r/eSpDR and jochenhammes/esp32-sdr-trx at revision `6de35a5138c8f6d7bf6af2b6c8dd0c99342e72f0`. See the original [notice](core/esp32s3/components/espdr/NOTICE) and [0BSD license](core/esp32s3/components/espdr/LICENSE). The optimized FFT incorporates [Espressif ESP-DSP](core/esp32s3/components/lora_modem/LICENSE.esp-dsp). The MeshCore port includes [MeshCore](meshcore/LICENSE-MeshCore.txt) patches and uses [Ed25519](meshcore/kiss/LICENSE-Ed25519.txt). Vendor PHY libraries are supplied by the build frameworks.
