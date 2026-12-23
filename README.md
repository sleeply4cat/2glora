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

## Frequency calibration

Run `freqcal` on each Companion and Repeater via the local CLI. The board measures both external LTE downlinks (2665 and 2675 MHz) together, with no SDR or peer required. Normal packet reception pauses during the measurement. Allow several seconds. Both signals must be available locally. KISS measures only and returns the same text inside a SetHardware response (request `C0 06 6A C0`, response prefix `C0 06 EA`).

The [console tool](meshcore/tools/freqcal.py) requires Python 3 and pyserial. Close other clients on the port first. Choose the command for your device and substitute its port.

```sh
python3 meshcore/tools/freqcal.py companion /dev/ttyACM1
python3 meshcore/tools/freqcal.py repeater /dev/ttyACM0
python3 meshcore/tools/freqcal.py kiss /dev/ttyUSB0
```

`> freqcal OK 2665=-23190 2675=-23210 ppb error=-56770 Hz @ 2447000000 Hz applied=yes`

The two signed estimates are in parts per billion. A negative error means the uncorrected oscillator runs low. Companion and Repeater apply the inverse correction to RX and TX, including subsequent channel changes. The nominal radio profile stays unchanged. Repeating the command replaces the previous RAM correction. KISS reports `applied=no`.

`freqcal FAIL` reports why the measurement or tuning failed. A missing or weak reference or a difference above 1000 ppb leaves any previous correction unchanged. A restore error means radio operation could not be verified.

### Automatic calibration

Companion and Repeater support an opt-in setting, off by default. Use the same CLI on all three platforms.

- `set freqcal.auto on` saves the setting and calibrates immediately when switching it on. The board measures again at each boot and every 24 hours of uptime, between radio operations.
- `get freqcal.auto` shows the setting and the last automatic result since boot. It does not initiate a measurement.
- `set freqcal.auto off` disables scheduled measurements. The current correction lasts until reset or the next manual calibration.

Only the setting is saved. Failed measurements leave the previously applied correction unchanged, with the next automatic attempt due in 24 hours. At boot there is no previous correction. Use `freqcal` for an immediate manual measurement. KISS remains measurement-only.

The console tool accepts `--auto on`, `--auto status` and `--auto off` after the port. For example, run `python3 meshcore/tools/freqcal.py companion /dev/ttyUSB0 --auto on`. Opening a serial port can reset some boards, which triggers boot calibration when enabled.

The console tool exits with 0 on success, 1 on calibration failure and 2 on communication failure.

[Credits and licenses](CREDITS.md)
