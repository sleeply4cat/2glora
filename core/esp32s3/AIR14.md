# AIR14 receive backend for ESP32-S3

The default PlatformIO targets for S3 use AIR14 with 2 MiB of quad PSRAM. Build from the repository root after the usual bootstrap.

```sh
pio run -d core/esp32s3 -e esp32-s3
pio run -d meshcore -e mc-kiss -e mc-companion -e mc-repeater
```

The previous explicit AIR14 target names remain available. For the original streaming receiver without PSRAM initialization use the following targets.

```sh
pio run -d core/esp32s3 -e esp32-s3-stream
pio run -d meshcore -e stream-kiss -e stream-companion -e stream-repeater
```

Use the same profile commands and extended packet reads as on the standard S3. Each of SF6, SF7 and SF8 works with 62,500, 125,000 and 203,125 Hz. The explicit header supplies CR 4/5 through 4/8 on each packet. Wire lengths are 1–255 bytes. The host tests separately exercise 256-byte internal paths with the length supplied after the header. Zero has no extended-length meaning.

The SDK uses AIR14 for split reception with CRC required. Optional-CRC monitoring goes through the original decoder. Verify the active backend with SDK statistic 427 after a capture and check 303 for an archive overrun. A KISS build with successful allocation includes AIR14 in the manufacturer string. Companion and Repeater answer `get radio.backend` with `AIR14` or `stream`. If the workspace allocation fails, the streaming path remains available. Use the dedicated streaming build on S3 boards without PSRAM.

## Data path

The existing acquisition code handles the radio, bandwidth conversion, preamble and sync. It passes the estimated header position and both CS8 phases to the application core. The first block has six codewords for SF6 and SF8, including the first payload nibble, and five for SF7. SF6 uses its full-rate header and longer lead. Header search considers 1,020 length/rate pairs, the extra nibble when present and both half-symbol ambiguities.

The correlation path uses 128, 256 or 512 complex samples per symbol. A folded inverse FFT yields soft scores. The decoder enumerates independent bases of the selected code, including the distinct parity code for 4/5. It limits the search to three spectral choices per independent column. The CRC check covers the dewhitened payload. For clear headers on packets of at least 64 bytes, an initial pass combines the two dechirped aliases in one FFT. Its fractional-bin estimate only selects a demodulation basis within that pass. Failure returns the job to the correlation path. No estimate changes the radio, the transmitter or a later packet.

The receiver checks up to nine ranked correlation grids. Pressure cuts, local fade checks and a single background retry bound work on damaged frames. A local repair can schedule another full decode. Only a complete CRC-checked result reaches the application.

## Memory and scheduling

The application core owns the queue of eight candidates. No allocation occurs in the sample pump. The shared PSRAM arena is 1,961,984 bytes. At 62.5 and 125 kHz, 262,144 chips form the ring and the remaining 913,408 bytes hold snapshots. At 203.125 kHz, 488,448 chips form the ring and 8 KiB remain for header scratch. Wide jobs read directly and expire if the writer catches them. The spectrum cache, header templates, local retry data and result store also reside in PSRAM. The internal heap supplies the receiver workspace and two 8 KiB score tables.

Companion and Repeater allocate their long-lived MeshCore objects preferentially in PSRAM. RF history is allocated before the USB driver and SPIFFS. A synchronized job keeps the receiver busy during AIR14 processing. Once a packet is ready, the application can keep receiving other pending jobs until the packet queue fills or the capture deadline expires. Packet power comes from the decoded job’s own IQ history.

The receiver keeps the most recent 32 decoded payloads in 8 KiB of PSRAM. It suppresses a second successful decode of the same bytes within eight chips of the same header. Later retransmissions still reach MeshCore, which applies its own network duplicate policy.

The SDK can retain 64 results and drain queued work for up to one second after a capture. The packet API delivers synchronously through the record hook and skips the offline drain on a stop request. A continuous consumer can receive more than 64 packets. Under sustained traffic an incomplete decode can expire, be evicted or be interrupted by a TX request. There is no hard real-time guarantee.

| SDK statistic | Meaning |
| --- | --- |
| 3, 4, 5, 256 | Input gaps, lost acquisition candidates, skipped detector windows, lost probes |
| 300, 301, 302 | Largest internal block before workspace allocation, workspace bytes, score table bytes |
| 303, 304 | Active history capacity in bytes, total chips archived |
| 410, 411, 413, 414 | Offers, coalesced candidates, evictions, expirations |
| 419, 420, 422, 423 | Successful jobs, queue high-water mark, cycles spent, maximum step cycles |
| 424, 425, 426, 427 | Drain cycles, unfinished jobs, full result store, allocated workspace bytes |
| 428, 429, 439, 441 | Payload attempts, blocks, live results, total results |
| 442, 443, 444, 445 | Longest stage ID, maximum completion lag in chips, truncated jobs, unfinished jobs excluding truncation |
| 542, 543, 544 | Direct reads started, successful, expired during processing |

Cycle totals and chip counters are unsigned 32-bit values. Compare counters over bounded windows. Candidate losses include unsuccessful detector hypotheses and cannot be counted as distinct lost packets.

Run `tests/check.sh` to exercise the encoder/decoder matrix, the ring seam, interrupted captures, expiry and the internal length boundary.
