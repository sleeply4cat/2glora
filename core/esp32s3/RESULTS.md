# ESP32-S3 receiver measurements for v0.1.2

AIR14 R2 delivered **594 of 594 scheduled packets** during two radio sweeps at 2447 MHz. The transmitter waited 90 ms between commands. On the widest channel, processing can take longer than the incoming signal, so allow for queueing under sustained traffic.

## Radio tests

Two ESP32-S3 boards ran the SDK at the same nominal frequency without manual frequency correction. The receiver had to deliver each payload exactly once, with valid CRC and matching bytes, before capture stopped. Across all completed groups, SDK counters 3, 4, 5, 256, 413 and 414 stayed at zero. The receiver lost USB power during some runs. Interrupted groups were repeated in full and excluded from the counts.

| Sweep | Settings | PHY payloads per setting | Live deliveries |
| --- | --- | --- | ---: |
| Mixed lengths | 108 | 1 byte, one varying intermediate length and 255 bytes | 324/324 |
| Long frames at CR 4/7 and 4/8 | 54 | 193, 223, 247, 254 and 255 bytes | 270/270 |

The 108 settings combine SF6, SF7 and SF8, bandwidths of 62.5, 125 and 203.125 kHz, code rates 4/5 through 4/8 and preambles of 4, 8 and 32 symbols. MeshCore roles use 32 symbols. The SDK exercises the radio and PHY. These counts do not cover MeshCore routing, client behavior or continuous operation across a power loss.

## Length and timing tests

The host ran 91,368 single-frame cases with exact delivery. Each of the first three sweeps covers every length from 1 to 255 bytes in every setting. The host drains queued work between input blocks, so these tests measure decoding correctness independently of processing speed.

| Input | Frames |
| --- | ---: |
| Nominal | 27,540 |
| Random offsets up to ±16 kHz and ±8 ppm | 27,540 |
| 0 dB SNR with alternating ±16 kHz offsets and clock errors up to ±8 ppm | 27,540 |
| Fixed offset and noise sweeps at selected lengths | 3,240 |
| Independent holdout | 864 |
| All lengths from 192 to 255 bytes at CR 4/7 and 4/8 | 3,456 |
| AddressSanitizer and UndefinedBehaviorSanitizer pilot | 1,188 |

See [how to run the matrix](AIR14.md#release-matrix). The generated sweeps used `AIR14_SEED=190312026` and the sanitizer pilot used `836313`. Separate regressions cover delayed SF8 acquisition, ring rollover, narrow SF6 sync and duplicate delivery after cancellation.

## Sensitivity and collisions

The following table counts exact host deliveries out of **2,592 per cell**. Each cell combines three bandwidths, four code rates, three preambles, lengths of 6, 64 and 255 bytes, and 24 noise trials. These are simulated in-band SNR values. They do not establish a receiver sensitivity in dBm.

| SNR | SF6 | SF7 | SF8 |
| ---: | ---: | ---: | ---: |
| −16 dB | 0 | 4 | 0 |
| −14 dB | 0 | 96 | 147 |
| −12 dB | 0 | 561 | 1,163 |
| −10 dB | 30 | 1,781 | 2,083 |
| −8 dB | 831 | 2,496 | 2,569 |
| −6 dB | 2,252 | 2,584 | 2,592 |
| −4 dB | 2,577 | 2,592 | 2,592 |

One six-byte output at SF7 and −14 dB had a valid CRC but different bytes. It is excluded from the exact count. Independent CRC calculation confirmed the collision.

With SF7 and a 32-symbol preamble, the receiver recovered **both packets in 2,007 of 2,112** simulated overlaps. The weaker signal was at −8 dB. The relative levels were −12, −6, 0, +6 and +12 dB, with starts separated by 2–89% of a frame. Replaying identical samples before and after fractional alignment gave 89 new pair recoveries and one lost pair. No extra or duplicate packets appeared in the two overlap sets.

## Processing time on ESP32-S3

The instrumented SDK measured 27 noise-only captures and 324 frames at each signal level. Each signal sweep used 6, 64 and 255 bytes across all 108 settings. Values are median application-core processing time divided by input duration. They include deferred AIR14 work and exclude the separate frontend FFT and input submission. A value above 100% means work accumulated during the capture.

| Bandwidth | Noise only | +6 dB | −10 dB | Exact at +6 dB | Exact at −10 dB |
| --- | ---: | ---: | ---: | ---: | ---: |
| 62.5 kHz | 26.9% | 42.0% | 51.6% | 108/108 | 55/108 |
| 125 kHz | 41.5% | 66.9% | 91.9% | 108/108 | 62/108 |
| 203.125 kHz | 68.9% | 103.5% | 136.6% | 108/108 | 66/108 |

At 203.125 kHz, 69 of 108 strong-signal cases and 68 of 108 weak-signal cases exceeded the input duration. The receiver can absorb short bursts in PSRAM. Continuous back-to-back delivery at this bandwidth is not guaranteed.
