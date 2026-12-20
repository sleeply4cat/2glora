/*
 * Streaming LoRa demodulator for a CS8 stream normalized to two samples per chip.
 *
 * The stream arrives as capture units (lora_demod_put, ping-pong slots,
 * sequence-tagged). lora_demod_pump() turns them into chip-rate samples (DC
 * removal, 17-tap FIR, both decimation phases) in a ring and runs the
 * preamble detector and the time-sliced decoder; every call does as many
 * steps as its cycle budget allows, so it can sit in another loop's idle
 * moments. Pipeline, as in the whole-buffer reference decoder
 * (reference/lora_decode.c) and the Python prototype:
 *
 *   250 ksps cs8 -> DC removal -> FIR(17), decimate by 2, both phases
 * -> int8 chip ring, sized for long SF7 frames (128 symbols per phase on ESP32)
 *   -> pre-detector: autocorrelation at the symbol delay over ring 0, a few
 *      multiplies per chip; only while it is high (a train of up-chirps),
 *      detector windows: 128 chips every 32 chips, dechirp + FFT-128,
 *      peak/median > 6, a few windows with one stable bin
 *   -> frame: scan back to the train start, SFD check, sync alignment +-3
 *      chips, fractional offset (lambda) from the preamble, symbol windows
 *      with lambda rotation; candidates = 2 phases x 7 lambda offsets
 *   -> Gray -> diagonal deinterleave (SF-2 rows, 4/8 in the header block)
 *      -> Hamming -> dewhitening -> CRC-16 (SX127x variant)
 *
 * An accepted frame has a valid header and a valid CRC when present.
 * LORA_DETECT_AC 0 is the detector as first shipped: the windows run all the
 * time and a chain is 4 * (preamble - 2) of them.
 */
#ifndef LORA_DEMOD_H
#define LORA_DEMOD_H

#include <stdint.h>

#include "lora_dsp.h"

/* Longest payload the demodulator accepts. */
#define LORA_DEM_MAX_PAYLOAD LORA_MAX_PAYLOAD
#ifndef LORA_WIDE_INPUT_DIV3
#define LORA_WIDE_INPUT_DIV3 0
#endif
/* Decoded frames kept for the host. */
#define LORA_KEEP 8u

/* Chip-rate history per fractional decimation phase. */
#ifndef LORA_DEM_RING_CHIPS
#define LORA_DEM_RING_CHIPS 16384u
#endif
#define LORA_DEM_RING_BYTES (2u * LORA_DEM_RING_CHIPS)
#ifndef LORA_DEM_RING_RAM_BYTES
#define LORA_DEM_RING_RAM_BYTES (2u * LORA_DEM_RING_BYTES)
#endif
#ifdef LORA_ESP32
/* The first history phase shares RAM with the USB FIFO, which is idle in LoRa mode. */
#ifdef ESPDR_RX_HEAP
extern uint8_t *stream_ram;
void lora_allocate_rx(void *(*allocate)(unsigned));
#else
extern uint8_t stream_ram[];
#endif
#define LORA_DEM_RING_RAM stream_ram
#else
extern uint8_t lora_demod_ring_ram[LORA_DEM_RING_RAM_BYTES];
#define LORA_DEM_RING_RAM lora_demod_ring_ram
#endif
#ifdef LORA_DEM_SPLIT_HISTORY
#define LORA_PHASE1_DRAM_BASE 0x3FCF0000u /* dedicated DRAM outside the RF dump banks */
#ifndef ESPDR_RX_HEAP
_Static_assert(LORA_DEM_RING_BYTES == 32768u, "phase 1 must fit the reserved DRAM region");
#endif
_Static_assert(LORA_DEM_RING_BYTES <= LORA_DEM_RING_RAM_BYTES, "phase 0 does not fit the FIFO memory");
#else
_Static_assert(2u * LORA_DEM_RING_BYTES <= LORA_DEM_RING_RAM_BYTES, "ring does not fit its memory");
#endif
_Static_assert(LORA_DEM_RING_CHIPS % LORA_N == 0, "ring windows must not straddle the seam");

#define LORA_RESULT_CRC_OK 1u    /* payload CRC was present and verified */
#define LORA_RESULT_HEADER_OK 2u /* validated header; with CRC_OK clear, no payload CRC */

/* One decoded frame in memory. */
typedef struct {
    uint8_t payload[LORA_DEM_MAX_PAYLOAD];
    uint8_t len;          /* payload bytes, 0..LORA_DEM_MAX_PAYLOAD */
    uint8_t flags;        /* bit 0 crc_ok, bit 1 header_ok, bits 2..3 phase */
    int16_t snr_db_q2;    /* SNR estimate in dB, times 4 */
    int32_t cfo_hz;
    uint16_t quality_q4;  /* detector chain mean peak/median, times 16 */
    uint32_t start_chip;  /* ring position of the frame start */
} lora_result;

#define LORA_RECORD_BYTES 48u
#define LORA_EXTENDED_RECORD_BYTES 272u /* 256 bytes of payload storage + 16 of metadata */

/* Stats since the last lora_demod_set(), indexed by LORA_STAT_*. */
#define LORA_STAT_DETECTED 0  /* preamble chains that fired */
#define LORA_STAT_DECODED 1   /* valid header and, when present, valid payload CRC */
#define LORA_STAT_FAILED 2    /* detections rejected: no SFD, runaway, all candidates bad */
#define LORA_STAT_GAPS 3      /* units lost before the demodulator read them */
#define LORA_STAT_LOST 4      /* frames the ring overtook, or a gap cut */
#define LORA_STAT_SCAN_SKIP 5 /* detector windows the ring overtook */
#define LORA_STAT_WINDOWS 6   /* windows computed */
#define LORA_STAT_CYCLES 7    /* CPU cycles spent in lora_demod_pump() */
/* Only lora_demod_bench() / lora_demod_selftest() fill these (CPU cycles). */
#define LORA_STAT_WINDOW_CYC 8 /* one dechirp + FFT-128 window */
#define LORA_STAT_SAMPLE_CYC 9 /* one sample through FIR and ring */
#define LORA_STAT_PUMP_MAX 10  /* longest lora_demod_pump() call */
#define LORA_STAT_RATIO_MAX 11 /* highest detector peak/median, times 16 */
#define LORA_STAT_REJECTED 12  /* decode candidates rejected (header or CRC) before one was accepted */
#define LORA_STAT_AC_TRIG 13   /* pre-detector triggers (LORA_DETECT_AC) */
#define LORA_STAT_FEED_DIFF 14  /* lora_demod_bench(): vector FIR outputs that differ from the scalar ones */
#define LORA_STAT_STEP_MAX 15   /* longest pump step, CPU cycles (kept outside stat[]) */
/* A profiling build (LORA_BENCH_PARTS, with LORA_STAT_EXTRA >= 12). The self
 * test's lora_demod_bench() puts the idle cycle costs of a window's parts in
 * the first seven: the dechirp without and with the rotation, the FFT, the
 * powers, the median, the phase pass, a whole window with it. The last five
 * are live meters over the run: cycles in all windows, their number, the
 * longest one; cycles in the feed and the samples it took. */
#define LORA_STAT_PARTS 16
#ifndef LORA_STAT_EXTRA
#define LORA_STAT_EXTRA 0
#endif
#define LORA_STAT_COUNT (LORA_STAT_PARTS + LORA_STAT_EXTRA)
#define LORA_STAT_PROBE_LOST 256u /* acquisition proposals lost to queue pressure or expired history */
#define LORA_STAT_PROBE_PEAK 257u /* high-water mark of the proposal queue */
#define LORA_STAT_FRONTEND_MAX 258u /* longest RF-core acquisition FFT step, cycles */
#define LORA_STAT_BANK_LATE_MAX 259u /* latest RF bank switch, 16 MHz timer ticks past threshold */
#define LORA_STAT_GAIN_STEP_MAX 260u /* longest bank-boundary AGC commit, cycles */
#define LORA_STAT_ACQUISITION_WINDOWS 261u /* FFT windows published by the RF core */
#define LORA_STAT_VALID(i) ((i) < LORA_STAT_COUNT || \
    ((i) >= LORA_STAT_PROBE_LOST && (i) <= LORA_STAT_ACQUISITION_WINDOWS))
/* LORA_FFT_BENCH (lora_dsp.c): the FFT variants against each other - cycles,
 * errors against the float FFT, and the vector unit's answers to known
 * inputs - in the LORA_FFT_BENCH_STATS after the parts (loractl.py fftstat
 * reads them). */
#define LORA_FFT_BENCH_STATS 180

/*
 * Build switches of the feed and the detector; the tests and the audit
 * builds set them too (docs/AUDIT.md). 0 is the behavior the decoder was
 * first shipped with.
 */

/* 1: the feed in fixed point - int16 taps (Q15, the ring scale folded in),
 * Q6 samples, int32 accumulators; the same filter, and the int8 ring values
 * are those of the float feed up to the rounding of the taps. On the chip
 * the float feed cost 395 cycles per sample; this is a few multiplies per
 * tap, no libm. 0: the float feed the decoder was audited with. */
#ifndef LORA_FEED_FIXED
#define LORA_FEED_FIXED 1
#endif
/* 1: on the ESP32-S3 the feed's FIR runs on the vector unit - the seventeen
 * taps as ten ee.vmulas.s16.accx over the sample history, bit for bit what
 * the scalar loop computes (integers, a 40-bit accumulator). The host has no
 * such unit and compiles the scalar loop, which stays the reference:
 * lora_demod_bench() runs both on pseudo-random samples at every alignment
 * of the history and counts the differences in LORA_STAT_FEED_DIFF, so the
 * self test on the chip reports 0 there before anything is trusted. 0: the
 * scalar loop everywhere. */
#ifndef LORA_FEED_PIE
#if defined(__XTENSA__) && defined(LORA_ESP32)
#define LORA_FEED_PIE 1
#else
#define LORA_FEED_PIE 0
#endif
#endif

/* Detector window threshold, peak/median. The first firmware shipped with
 * 8; the Python reference and the whole-buffer decoder use 6. Above 6 the
 * detector cost the receiver about 3 dB (docs/CHAIN_STUDY_2026-12-08.md). */
#ifndef LORA_DETECT_RATIO
#define LORA_DETECT_RATIO 6.0f
#endif
/* 1: autocorrelation pre-detector (lora_demod.c, ac_chip): the detector
 * windows run only while it has fired. 0: the windows run all the time and
 * a chain is 4 * (preamble - 2) windows long. */
#ifndef LORA_SPECTRAL_RX
#define LORA_SPECTRAL_RX 0
#endif
/* Keep fractional I/Q through the resampler and chip FIR in SDK spectral RX. */
#ifndef LORA_RX_PRECISION
#define LORA_RX_PRECISION 0
#endif
#if LORA_RX_PRECISION && (!LORA_SPECTRAL_RX || !LORA_FEED_FIXED || !defined(ESPDR_STANDARD_PHY))
#error "LORA_RX_PRECISION requires the standard fixed-point spectral receiver"
#endif

#ifndef LORA_DETECT_AC
#define LORA_DETECT_AC (!LORA_SPECTRAL_RX)
#endif
#if LORA_DETECT_AC
/* Detector windows with one stable bin that confirm a trigger. */
#ifndef LORA_AC_CHAIN
#define LORA_AC_CHAIN 3u
#endif
/* Fire threshold as (|S| / E)^2 in Q8 - the coherent share of the last 128
 * chips of ring 0: 23 is 0.30^2. Chosen on the host (test_demod ac): frames
 * without a DC step, 100 per point - at 0.40 the frames decoded were 1, 15
 * and 49 at -8, -7 and -6 dB, at 0.30 they are 14, 51 and 86, for 3 false
 * triggers a minute in Gaussian noise (24 windows each, no false chain);
 * lower buys little, the FFT chain and the decoder limit there. The Python
 * model of docs/CHAIN_STUDY_2026-12-08.md normalized by the sum of the
 * products' magnitudes, which is 0.79 of the energy in noise: its "0.40" is
 * this 0.315. */
#ifndef LORA_AC_TH2_Q8
#define LORA_AC_TH2_Q8 23u
#endif
/* Evaluations in a row above it that open a trigger, one every 8 chips. A
 * longer run (8, 12) was tried with lower thresholds: a few more false
 * triggers saved, no more frames. */
#ifndef LORA_AC_RUN
#define LORA_AC_RUN 4u
#endif
#endif


/*
 * Real-time budget, in CPU cycles at 240 MHz. Every capture unit consumed
 * grants LORA_UNIT_BUDGET_CYCLES (the decimation leaves a core roughly
 * 160 000 cycles per unit); one pump call stops after LORA_PUMP_SLICE_CYCLES
 * or when the grant is spent - but always after at least one step, so the
 * demodulator never stalls, and so within LORA_PUMP_CALL_CYCLES (below).
 * lora_demod_set_budget(0) removes the limit.
 */
#ifndef LORA_UNIT_BUDGET_CYCLES
#define LORA_UNIT_BUDGET_CYCLES 120000u
#endif
#define LORA_BUDGET_MAX_CYCLES (4u * LORA_UNIT_BUDGET_CYCLES)
#ifndef LORA_PUMP_SLICE_CYCLES
#define LORA_PUMP_SLICE_CYCLES 24000u
#endif
/* How long one call may take: the slice plus the step that is running when
 * the slice ends. A step is a feed chunk or one detector or decoder window
 * and must keep within LORA_PUMP_STEP_CYCLES; the longest step seen is
 * metered in LORA_STAT_STEP_MAX (on the ESP32-S3, 2026-12-09: 40 127 cycles
 * at most, on either core). The capture's poll loop lets the
 * pump run only while a whole call still ends before a bank switch, so this
 * number is what makes that yield safe. */
#ifndef LORA_PUMP_STEP_CYCLES
#define LORA_PUMP_STEP_CYCLES 48000u
#endif
#define LORA_PUMP_CALL_CYCLES (LORA_PUMP_SLICE_CYCLES + LORA_PUMP_STEP_CYCLES)

/* Configures and enables (bit 0) the demodulator; bit 1 requires a CRC.
 * Bits 8..15 are the fixed preamble length for the legacy receiver
 * (4..255, 0 = 8). The spectral receiver locates the sync word and SFD in
 * the stream. Bits 16..23 are the sync word. Clears results and stats.
 * Returns 1 for an invalid configured length (1..3), 0 on success. */
unsigned lora_demod_set(unsigned arg);
#if LORA_RUNTIME_SF
/* Change SF between captures. Returns 1 for an unsupported SF. */
unsigned lora_demod_sf(void);
int lora_demod_set_sf(unsigned sf);
#endif
#ifdef ESPDR_STANDARD_PHY
unsigned lora_demod_bandwidth(void);
#if LORA_RX_PRECISION
/* A nonzero manual override replaces packet clock recovery and stretches
 * the input for positive values. Zero selects automatic recovery. Use between runs. */
int lora_demod_clock_trim(void);
int lora_demod_set_clock_trim(int tenths_ppm);
#endif
int lora_demod_set_bandwidth(unsigned bw);
int lora_demod_verify_resampler(void);
/* Consume one bounded I/Q chunk, without executing a detector or decoder window. */
void lora_demod_pump_feed(void);
#if LORA_RX_PRECISION && LORA_SF == 8
/* A feed chunk or one symbol, with no block decode or retry. */
#define LORA_PUMP_PAYLOAD_CYCLES 64000u
void lora_demod_pump_payload(void);
uint32_t lora_demod_poll_payload_max(void);
/* Run ready payload steps with the same guard as the live capture poll. */
void lora_demod_selftest_pump_payload(void);
#endif
#endif
/* Switches the demodulator on or off; configuration, results and stats stay. */
void lora_demod_enable(int on);
unsigned lora_demod_active(void);

#ifndef LORA_RX_SPLIT
#define LORA_RX_SPLIT 0
#endif
#if LORA_RX_SPLIT
#define LORA_RF_FFT_CYCLES (LORA_SF == 7 ? 11000u : 14500u)
/* Live dual-core mode. The RF core publishes decimated samples and acquisition
 * FFTs. The application core prepares chip history, searches and decodes. */
void lora_demod_begin_split(void);
int lora_demod_frontend_step(uint32_t budget);
void lora_demod_frontend_finish(void);
void lora_demod_bank_flip(uint32_t next_sequence, uint32_t late_ticks);
#endif

/* Resets the run state: ring position, feed, slots, detector, results. */
void lora_demod_begin(void);

/* Hands one unit (n complex cs8 samples, at most 256) to the demodulator;
 * called by the producing core once the unit is complete. */
void lora_demod_put(uint32_t sequence, const uint8_t *samples, unsigned n);
void lora_demod_put_core1(uint32_t sequence, const uint8_t *samples, unsigned n);
/* The SDK producer can attach pre-decimation ADC measurements to each unit.
 * Format is 0 for CS8, or 1 plus the number of fractional bits for CS16. */
void lora_demod_put_adc(uint32_t sequence, const uint8_t *samples, unsigned n, unsigned format,
                       unsigned checked, unsigned rails);
#if LORA_RX_PRECISION
#define LORA_INPUT_FRAC_BITS 3u
/* The SDK's decimator feeds little-endian CS16 with 0..3 extra fractional
 * bits. Legacy hosts and the modem self-test can still feed CS8. */
void lora_demod_put_cs16(uint32_t sequence, const uint8_t *samples, unsigned n, unsigned frac_bits);
uint32_t lora_demod_cs8_overrange(void);
uint32_t lora_demod_history_clipped(void);
unsigned lora_demod_history_scale_percent(void);

/* Split spectral receiver, called from the decoder task. Packet power is
 * sampled in the delivery callback. Zero means no energy or expired history. */
#ifdef LORA_RX_MONITOR
int lora_demod_receiving(void);
unsigned lora_demod_window_power(int packet);
#ifdef LORA_RX_NOISE_WINDOWS
unsigned lora_demod_noise_windows(unsigned *out, unsigned capacity);
#endif
#endif
#endif

/* Demodulator work within the budget. Returns 1 while work is left (call
 * again), 0 when there is nothing to do until more data arrives or the
 * budget is refilled. */
int lora_demod_pump(void);

/* The stream has ended; pending frames cannot complete. */
void lora_demod_finish(void);

/* Cycles granted per unit; 0: unlimited (the default). */
void lora_demod_set_budget(uint32_t unit_cycles);

/* The NBLORA_FETCH record of a frame, little endian: payload[32], u8 len,
 * u8 flags, i16 snr_db * 4, i32 cfo_hz, u16 quality * 16, u16 zero,
 * u32 start_chip. */
void lora_result_pack(const lora_result *f, uint8_t rec[LORA_RECORD_BYTES]);
/* LF version 2 uses the same metadata after 256 bytes of payload storage. */
void lora_result_pack_extended(const lora_result *f, uint8_t rec[LORA_EXTENDED_RECORD_BYTES]);

unsigned lora_demod_count(void);
const lora_result *lora_demod_result(unsigned i);
uint32_t lora_demod_stat(unsigned index);

/* A bench hook, called once per stored record with the record and its slot.
 * It runs inside the pump step, on whichever core pumps - in the SDK spectral
 * receiver that is core 1, bare-metal, interrupts off - so it must be short,
 * non-blocking, IRAM-resident, and must not touch the RTOS or newlib. Set it
 * before the first capture; NULL removes it. */
void lora_demod_set_record_hook(void (*hook)(const lora_result *f, unsigned slot));


/* Cycle costs of one window and one fed sample on this CPU, into the stats
 * LORA_STAT_WINDOW_CYC / LORA_STAT_SAMPLE_CYC. Call between runs: it feeds
 * junk into the ring. */
void lora_demod_bench(void);

/*
 * Self test, the same code on the host and on the chip: synthesizes n frames
 * (1..64) into the platform's test buffer and feeds them through put/pump
 * exactly as a capture would. Returns how many decoded bit-exact; the stats
 * hold the totals over all frames and the benchmark costs.
 */
#define LORA_SELFTEST_LONG 0x100u /* 255-byte frames, cycling all four CRs */
#define LORA_SELFTEST_BURST 0x200u /* CR 4/5 with one erased payload symbol */
unsigned lora_demod_selftest(unsigned n);

#endif /* LORA_DEMOD_H */
