# 2glora

MeshCore over 2.4 GHz LoRa using the ESP’s built-in Wi-Fi radio. No external LoRa module is required.

[Download firmware](https://github.com/sleeply4cat/2glora/releases/latest) · [Nightly](https://github.com/sleeply4cat/2glora/releases/tag/nightly) · [Build from source](BUILD.md)

## Hardware

| Board | Firmware | Serial interface |
| --- | --- | --- |
| ESP32-S3, 2 MiB quad PSRAM | [AIR14](core/esp32s3/AIR14.md) release images | Native USB |
| ESP8266, ESP-12E | Release images | UART, 115200 baud |
| ESP32-C3 | [Experimental release images](core/esp32c3/README.md) | Native USB |

## Installation

Choose **Companion** for a serial MeshCore client, **Repeater** for a standalone relay, or **KISS** for raw packet access. The examples below use Companion. Substitute `repeater` or `kiss` for the other roles.

| Board | File | Flash address |
| --- | --- | --- |
| ESP32-S3, first install | `mc-companion-s3-merged.bin` | `0x0` |
| ESP32-S3, update | `mc-companion-s3-0x10000.bin` | `0x10000` |
| ESP32-C3, first install | `mc-companion-c3-merged.bin` | `0x0` |
| ESP32-C3, update | `mc-companion-c3-0x10000.bin` | `0x10000` |
| ESP8266 | `mc-companion-esp8266.bin` | `0x0` |

**Full S3 and C3 images overwrite NVS.** To preserve your identity and settings, use the update image with the same partition layout and leave flash erase disabled.

## Radio settings

Use the same settings on both nodes. The default is **2447 MHz, SF7, 125 kHz, CR 4/5**. All roles use a 32-symbol preamble. Supported settings are SF6–8, CR 4/5–4/8 and bandwidths of 62.5, 125 and 203.125 kHz.

For ESP32-S3, see [AIR14 receiver measurements](core/esp32s3/RESULTS.md) for packet lengths, sensitivity, collision recovery and processing time. At 203.125 kHz, sustained traffic can outpace decoding.

[Credits and licenses](CREDITS.md)
