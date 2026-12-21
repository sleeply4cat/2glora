# Experimental ESP32-C3 modem

Tested with a 4 MiB C3, 40 MHz crystal and native USB Serial/JTAG. The ESP-IDF
version, register addresses, ROM calls, SRAM layout and 160 MHz CPU clock are
part of this port. Native USB carries the console, KISS and Companion
protocols. The radio and Repeater forwarding run without a USB host.

For Companion, Repeater and KISS, download the `-c3-` images from [Releases](https://github.com/sleeply4cat/2glora/releases/latest). See the [flash addresses](../../README.md#installation).

## Build and install

After the repository bootstrap, run from the firmware repository root.

```sh
export PLATFORMIO_CORE_DIR="$HOME/.cache/2glora-s3sdk-pio"
.venv/bin/python -m pip install esptool==5.7.0
.venv/bin/pio run -d core/esp32c3 -e esp32-c3
meshcore/pio.sh run -e c3-companion -e c3-repeater -e c3-kiss
ESPTOOL_PYTHON=.venv/bin/python meshcore/tools/images.sh c3 companion build/c3
```

For the other roles, replace `companion` with `repeater` or `kiss`. The merged
image starts at 0 and overwrites NVS. An application-only update starts at
0x10000 and needs the matching bootloader and partition table. The standalone
modem uses a different layout. To install any environment from its build
directory without writing the gaps, set PORT to the C3 USB path and run
from the repository root, changing B as needed.

```sh
B=meshcore/.pio/build/c3-companion
.venv/bin/python -m esptool --chip esp32c3 --port "$PORT" write-flash \
  --flash-mode dio --flash-freq 40m --flash-size 4MB \
  0 "$B/bootloader.bin" 0x8000 "$B/partitions.bin" 0x10000 "$B/firmware.bin"
```

## Interfaces

MeshCore uses its existing Companion USB, Repeater CLI and KISS protocols.
The default radio profile is 2447 MHz, SF7, 125 kHz, CR 4/5. The nominal
power range is −5 through 20. All C3 roles and the console use the same
C3-specific PA selector table. The digital tone attenuation stays at code 68.
The driver checks PBUS (5, 1) before keying the tone and restores the saved
setting after transmission. A write or readback failure returns status 6.
Requests −4 and −3 share one selector. `get radio.power` reports the request
and its selector. The nominal labels describe relative steps with PBUS 104
as the +11 reference. Absolute power in dBm has not been measured.
Use `get radio.clock`, `get radio.errors`, `get radio.agc`, `get radio.tx`,
`get radio.timing`, `get radio.capture` and `get radio.memory` on the two full roles.

The standalone build is a packet test console. Send ASCII lines terminated
by LF on native USB. It does not implement S3 raw I/Q streaming or the binary
SDK control protocol.

```text
info
rt
capture
set 2447000000 125000 7 5 7
tx 000102ff
```

The five fields are centre in Hz, bandwidth in Hz, SF, CR denominator and
nominal power. Payloads contain 1–255 bytes. RX lines carry CFO in Hz, SNR
in quarter dB, relative signal level and hexadecimal payload. TX status 0
means local completion. A late PLL write can still degrade the waveform.
Status 6 indicates a missed interval or a PA setup or restore failure.

## Capture and timing

Each 512 µs bank holds 8192 complex ADC samples. A rectangular filter
sums every sample over a half chip (128, 64 or alternating groups of 39
and 40 samples at 62.5, 125 and 203.125 kHz). The ring holds 32768
signed 8+8 bit pairs. The even phase stays in CPU RAM. The odd phase
uses mirrored storage and a shared prefix in RTC RAM. Two RTC buffers
occupy 7168 bytes in total. The capture layout reserves all of block A
and the first 64 KiB of B outside the heap.

Use `rt` on the modem or `get radio.timing` on Companion and Repeater.
A profile reset clears the timing counters. One microsecond is 160 cycles.

* `banks` counts completed banks. `lag` is the maximum switch delay and
  `pc` is the caller at that maximum. `merged` counts ADC words recovered
  from IRQ diversions. A delay beyond the guard or a full IRQ buffer
  aborts capture and increments `gaps` in the RX statistics.
* `peak` is the maximum bank processing time. `free` is the minimum
  time left until the next switch. `overruns` counts negative margins.
  The decoder also needs part of this time. `stack` is the worker's
  minimum remaining stack in bytes.
* `backlog` is the largest FFT input age in complex pairs. `lost` in RX
  statistics counts stale reads detected by the decoder. `expired`
  counts abandoned alignment retries once the preamble has expired.
  `parity` counts unsuccessful captures with a CR 4/5 parity error.
  These failure categories can overlap.

Use `capture` or `get radio.capture` to diagnose interruptions since the
last profile reset. The counters separate late switches beyond the guard
(`guard`), invalid ADC positions (`index`), exhausted shadow storage
(`words`) and exhausted span descriptors (`runs`). Multiple counters
can describe the same interruption. `max_words` and `max_runs` show the
largest saved amounts within one bank. Packet signal estimates use up to
16 observations during the repeated preamble. The last processed bank
can already contain silence by the time the decoder verifies the CRC.

`restored` counts single-symbol erasures recovered in CRC-valid CR 4/5
frames. In each five-symbol data block the decoder can use parity to
restore one isolated low-confidence peak when only one row fails parity
and the proposed Gray symbol is one bin away. At most one such repair is
allowed across the last two payload bytes and the CRC together.

## Limits

* RX and TX use the configured frequencies. Chip timing is derived from
  the nominal CPU clock and configured bandwidth. Packet measurements
  must never retune the radio or affect later frames. The decoder uses
  CFO only within the current frame and reports it for diagnostics.
  Crystal mismatch can prevent reception even after successful traffic
  in the opposite direction.
* `info` and `get radio.clock` report RX/TX interrupt counts and `max`
  (longest interrupt dispatch in CPU cycles, excluding vector entry and exit).
* ADC capture alternates SRAM grants every 512 µs. The capture task, TCB,
  ISR stack and static data must stay below 0x3fca0000. A linker assertion
  checks the boundary. When the ADC owns B, the ESP-IDF
  interrupt wrapper diverts writes to A while the ISR uses B, then saves
  the affected span for merging. Nested IRQs leave the writer on A. Recheck the vector and stack layout after IDF changes.
  Reserve the highest task priority for this driver. Do not add DMA clients
  or Wi-Fi on the same banks.
* IRQs and both watchdogs remain enabled. A long ISR can cost an ADC window
  or PLL update. Lower priority tasks can wait for a whole packet (about
  2.3 s at SF8, 62.5 kHz, CR 4/8 and 255 bytes). KISS reports temperature
  for diagnostics only. The standalone console drops output if USB stalls.
* Reception is intermittent, particularly with long packets at SF8. A long
  frame may outlive the history needed for another alignment attempt. Signal,
  noise and output power are estimates. Absolute RF power, sensitivity,
  emissions and long-term thermal behaviour are unverified.
