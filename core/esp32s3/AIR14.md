# AIR14 receive backend for ESP32-S3

All S3 builds require 2 MiB of quad PSRAM. See [v0.1.2 receiver measurements](RESULTS.md) for validated modes and throughput limits. After [bootstrap](../../BUILD.md), build from the repository root.

```sh
core/esp32s3/pio.sh run -e esp32-s3
meshcore/pio.sh run -e mc-kiss -e mc-companion -e mc-repeater
```

Each of SF6, SF7 and SF8 works with 62,500, 125,000 and 203,125 Hz. The explicit header supplies CR 4/5 through 4/8 on each packet. Wire lengths are 1–255 bytes. The host tests separately exercise 256-byte internal paths with the length supplied after the header. Zero has no extended-length meaning.

AIR14 accepts packets with CRC. Startup fails if PSRAM or workspace allocation is unavailable. An archive overrun stops decoding until the next capture. SDK statistic 427 reports workspace bytes. Statistic 303 reports active archive capacity in bytes and drops to zero on overrun. KISS identifies AIR14 in the manufacturer string. Companion and Repeater report `AIR14` for `get radio.backend`.

## Data path

The split S3 receiver uses a coherent detector for SF7 with a 32-symbol preamble and sync word 0x34. It uses the group-delay matched input and a 24-symbol DFT on the existing dechirped FFT bins. The standard spectral detector handles the other profiles. Both paths use the same AIR14 decoder. Frequency and timing estimates only affect demodulation of the current frame.

At SF8 and 203,125 Hz, acquisition retains 65,536 chips of history. Windows starting less than 16,384 chips behind the writer use the internal ring. Older windows read the same two CS8 phases from the AIR14 archive. This profile leaves the archive unmodified. The FFT frontend and archive writer use only the internal ring. Gaps invalidate preceding acquisition history.

For the coherent profile, each primary CRC success from 1 through 255 bytes can enqueue one cancellation job. The alignment fit uses eight upchirps from the preamble so payload clock skew does not shift the subtraction reference. Idle steps interpolate the correlation peak between half-chip samples, align the re-encoded symbols, subtract them from the AIR14 archive and search the residual. Recovered packets do not enqueue further cancellation jobs. The queue holds eight jobs. Primary acquisition and decoding take priority over this work. When an earlier overlapping packet has already failed, the receiver retains its synchronization for use after subtraction. The residual FFT scan covers the cancelled waveform and the preceding preamble interval. The SIC pass is opportunistic and can expire under sustained traffic. At 203.125 kHz the scheduler reserves one maximum SF7 frame of writer progress before starting subtraction and before searching the residual. This leaves time to validate the header and copy a payload before ring rollover. Statistic 903 includes cancelled SIC work.

The acquisition code handles the radio, bandwidth conversion, preamble and sync. It passes the estimated header position and both CS8 phases to the application core. The first block has six codewords for SF6 and SF8, including the first payload nibble, and five for SF7. SF6 uses its full-rate header and longer lead. Header search considers 1,020 length/rate pairs, the extra nibble when present and both half-symbol ambiguities. The three timing grids share a single nine-symbol snapshot so the writer cannot overwrite the side projections during scoring. It caches the per-column scores and the maximum over the extra bit in unused FEC scratch. Only hypotheses whose upper bound can improve the score need the full nibble search. On the standard detector, a legal header must also explain at least 55% of the sum of the eight unrestricted maxima.

The correlation path uses 128, 256 or 512 complex samples per symbol. A folded inverse FFT yields soft scores. The decoder enumerates independent bases of the selected code, including the distinct parity code for 4/5. It limits the search to three spectral choices per independent column. At CR 4/5 through 4/7 it packs the columns into two words and evaluates the same bases with bytewise XOR. The reference test compares scores, selected words and tie order. The CRC check covers the dewhitened payload. For clear headers on packets of at least 64 bytes, and for clear headers of all lengths on coherent SF7, the standard wide profile and narrow SF8, an initial pass combines the two dechirped aliases in one vector Q15 FFT. A complete non-tail block whose individual maxima form a legal codeword already attains the soft score bound. Other blocks use the ranked search, including the coupled CRC margin. Its fractional-bin estimate only selects a demodulation basis within that pass. Failure returns the job to the correlation path. No estimate changes the radio, the transmitter or a later packet.

For weak SF8 preambles of 32 symbols the receiver fits the seven complete upchirps immediately preceding the sync pair. For SF7 with a 32-symbol preamble the fast payload pass uses the same clear-header threshold as the wide profile.

At SF6 in all three bandwidths, the detector also checks normalized complex autocorrelation across the last four to eight preamble chirps before submitting a header. The magnitude threshold is 0.10. This keeps isolated strong payload peaks from occupying the decode queue.

At 62.5 and 203.125 kHz the receiver takes the polyphase output at the matched group delay. Standard SF7 at 203.125 kHz uses a dedicated 13-phase channel filter in the 39/32 resampler. This provides noise rejection without a second 17-tap pass. The coherent path retains its original taps. During wide-band scanback, a delayed candidate uses the measured suffix of the preamble once less than 16 symbols of history margin remain. The sync position does not move. On the wide direct-read path, a header score above three times the square root of the chip count enables the fast payload pass. Header validation and payload CRC remain mandatory. In the narrow band, it uses the cross-phase of the two sample phases to resolve the half-band ambiguity and checks both adjacent symbol grids. Narrow SF6 scores both sync tones at the measured fractional bin on all three candidate grids. It uses seven complete upchirps for the cross-phase estimate when available. A strong first sync tone with a disputed second tone still requires verification of both suffix chirps. On weak narrow SF6 trains it also uses the half-chip cross-phase to position the SFD window before the FFT. On the standard detector at 62.5 kHz, and for 125 kHz candidates beyond 0.2 of the bandwidth, the header search compares three timing projections and includes symmetric half-bin carrier hypotheses for both aliases. The fast pass uses the decoded header tones to initialize the first data block. Its demodulation basis follows the residual and its slope each symbol. The state resets for each packet. All timing and carrier hypotheses are local to the current candidate.

The receiver checks up to nine ranked correlation grids. Pressure cuts, local fade checks and a single background retry bound work on damaged frames. A local repair can schedule another full decode. Only a complete CRC-checked result reaches the application.

## Memory and scheduling

The application core owns the queue of eight candidates. No allocation occurs in the sample pump. The shared PSRAM arena is 1,961,984 bytes. For the standard detector at 62.5 and 125 kHz, 262,144 chips form the ring and the remaining 913,408 bytes hold snapshots. At 203.125 kHz, the receiver reserves 9 KiB of header scratch and enough payload rows for a maximum-length soft search. This leaves 444,160, 412,416 and 355,072 chips for SF6, SF7 and SF8 respectively. The fast pass reads directly. Each soft search copies its payload once so retries can revisit the first symbol even after ring rollover. The coherent profile reserves 64 KiB at the top of the same arena. This leaves 847,872 bytes for snapshots at 62.5 and 125 kHz, or 396,032 chips plus scratch and the payload rows at 203.125 kHz. The spectrum cache, header templates, local retry data and result store also reside in PSRAM.
The SDK and all three MeshCore roles keep the receiver workspace and both 8 KiB score tables in internal SRAM. Each table consists of eight separately allocated 1 KiB rows, so initialization can use fragmented memory. If any allocation fails, initialization frees all partial allocations and the receiver stays unavailable.

Three complex vectors share 12 KiB of aligned SRAM across profiles. SF8 uses all 512 entries per vector. SF7 needs 256 entries per vector, leaving 4 KiB for coherent synchronization and 2 KiB for interference cancellation. Switching spreading factors rebuilds the transform tables before reception starts.

Companion and Repeater allocate their long-lived MeshCore objects in PSRAM, including their pools of 16 and 32 packets respectively. The queue lengths and packet sizes are unchanged. RF history is allocated before the USB driver and SPIFFS. A synchronized job keeps the receiver busy during AIR14 processing. Once a packet is ready, the application can keep receiving other pending jobs until the packet queue fills or the capture deadline expires. Packet power comes from the decoded job’s own IQ history.

The receiver keeps the most recent 32 decoded payloads in 8 KiB of PSRAM. It suppresses a second successful decode of the same bytes within eight chips of the same header on the standard profile or half a symbol (64 chips) on the coherent profile. Later retransmissions still reach MeshCore, which applies its own network duplicate policy.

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
| 560–565 | Coherent bin processing cycles and maximum, checked and offered candidates, sync cycles and maximum |
| 900–905 | SIC submissions, subtractions, scans, discarded jobs, residual offers, recovered packets |
| 906–911 | SIC cycles, maximum step cycles, queue peak, recoveries and scans before stop, residual workspace bytes |
| 542, 543, 544 | Direct reads started, successful, expired during processing |

Cycle totals and chip counters are unsigned 32-bit values. Compare counters over bounded windows. Candidate losses include unsuccessful detector hypotheses and cannot be counted as distinct lost packets.

Run `tests/check.sh` to exercise the encoder/decoder matrix, the ring seam, interrupted captures, expiry and the internal length boundary.

## MeshCore scheduling

On S3, Companion and Repeater poll for serial input and scheduled work every 24 ms without clearing the acquisition history. A coherent preamble needs 24 complete SF7 symbols, which take 24.576 ms at 125 kHz and 49.152 ms at 62.5 kHz. A periodic capture restart can prevent acquisition entirely. A pending event can wait up to three seconds for in-flight demodulation. A full receive queue is serviced immediately. Channel sampling continues during idle reception.

## Release matrix

Run from the repository root. The backlog test holds acquisition for 24,000 chips in a private host build and checks 36 wide SF8 packets for live delivery and losses. Each matrix command writes one space-separated row per frame and fails on a missing, extra, corrupt or late delivery, a stream discontinuity or an incomplete coherent subtraction.

```sh
tests/air14_backlog.sh
tests/air14_matrix.sh tx-segments > /tmp/air14-tx-segments.log
tests/air14_matrix.sh coherent-drift > /tmp/air14-coherent-drift.log
tests/air14_matrix.sh sic-residual > /tmp/air14-sic-residual.log
tests/air14_matrix.sh sync-edge > /tmp/air14-sync-edge.log
tests/air14_matrix.sh full > /tmp/air14-full.log
tests/air14_matrix.sh offsets > /tmp/air14-offsets.log
tests/air14_matrix.sh edge > /tmp/air14-edge.log
tests/air14_matrix.sh noise > /tmp/air14-noise.log
tests/air14_matrix.sh noisy-lengths > /tmp/air14-noisy-lengths.log
tests/air14_matrix.sh holdout > /tmp/air14-holdout.log
```

The tx-segments sweep samples the phase schedule produced by the S3 transmitter at receiver input times. It runs 9,180 cases across all 36 radio modes and lengths 1–255 with the 32-symbol MeshCore preamble. This checks the fixed-point segment parameters and phase index through to exact payload delivery. DAC playback timing and analog impairments require separate hardware tests.

The coherent-drift sweep covers all lengths at SF7 with 32 preamble symbols, ±42 ppm sample clock error and independently varied carrier offsets within ±4% of the bandwidth. Both sic-residual cases require exactly one delivery after subtraction, including a quarter-symbol alias. The sync-edge regression replays seven SF6 cases at 62.5 kHz with fixed noise and ±16 kHz offsets. Set `AIR14_SEED` to an integer for an independent repeat of the generated sweeps, for example `AIR14_SEED=190312026 tests/air14_matrix.sh noisy-lengths`. Fixed regression cases ignore this setting.

The full sweep covers every explicit length at SF6–8, all three bandwidths, all four code rates and preambles of 4, 8 and 32 symbols. The offsets sweep repeats all lengths with new payloads and independent uniform errors up to ±16 kHz and ±8 ppm. The edge sweep uses seven lengths at ±16 kHz and ±8 ppm. The noise sweep uses eight lengths with those same offsets and 0 dB in-band SNR. The noisy-lengths sweep repeats every length at 0 dB with alternating ±16 kHz offsets and clock errors up to ±8 ppm. The holdout uses independent payloads, noise, timing, three randomly selected lengths and 255 bytes at 0 dB, with independent carrier offsets up to ±12 kHz and clock errors up to ±8 ppm. The input format follows the SDK, CS8 at 203.125 kHz and CS16 elsewhere. The host drains available work after each input block. Measure throughput on hardware separately.

Columns are SF, bandwidth in Hz, CR index, preamble, bytes, seed, carrier offset divided by bandwidth, clock error in ppm, exact deliveries, unexpected deliveries, and SDK statistics 3, 4, 5, 410, 417, 418, 425, 439, 900, 901 and 903.
