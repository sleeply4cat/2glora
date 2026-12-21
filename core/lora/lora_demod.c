/*
 * Streaming LoRa demodulator at two complex samples per chip.
 */
#include "lora_demod.h"
#include "lora_agc.h"

#ifdef ESPDR_STANDARD_PHY
#include "lora_resample.h"
#include "narrowband.h"

#if LORA_RX_PRECISION
#include "lora_clock.h"
static struct lora_clock clock_trim;
static int clock_tenths_ppm;
static uint32_t clock_step = LORA_CLOCK_ONE, clock_step_wide;

int lora_demod_clock_trim(void)
{
    return clock_tenths_ppm;
}

int lora_demod_set_clock_trim(int tenths_ppm)
{
    if (tenths_ppm < -LORA_CLOCK_LIMIT_TENTHS_PPM || tenths_ppm > LORA_CLOCK_LIMIT_TENTHS_PPM)
        return 1;
    clock_tenths_ppm = tenths_ppm;
    clock_step = (uint32_t)((int32_t)LORA_CLOCK_ONE -
                            (int32_t)((int64_t)tenths_ppm * LORA_CLOCK_ONE / 10000000));
    clock_step_wide = (uint32_t)(((uint64_t)clock_step * LORA_WIDE_DOWN + LORA_WIDE_UP / 2u) / LORA_WIDE_UP);
    return 0;
}
#endif

static struct lora_resampler resampler;
static unsigned bandwidth_hz = NBLORA_BW_DEFAULT;

unsigned lora_demod_bandwidth(void)
{
    return bandwidth_hz;
}

int lora_demod_set_bandwidth(unsigned bw)
{
    if (bw != NBLORA_BW_NARROW && bw != NBLORA_BW_DEFAULT && bw != NBLORA_BW_WIDE)
        return 1;
    bandwidth_hz = bw;
    return 0;
}

int lora_demod_verify_resampler(void)
{
    struct lora_resampler history;
    for (unsigned i = 0; i < 2u * LORA_RESAMPLE_TAPS; i++) {
        history.i[i] = (int16_t)((61u * i + 113u) % 8192u) - 4096;
        history.q[i] = 4095 - (int16_t)((719u * i + 31u) % 8192u);
    }
    for (unsigned j = 0; j < LORA_RESAMPLE_TAPS; j++) {
        for (unsigned phase = 0; phase <= 13u; phase++) {
            const int16_t *taps = phase == 0u ? lora_taps_half[0] : lora_taps_wide[phase - 1u];
            int32_t i, q;
            lora_resample_pair(history.i + j, history.q + j, taps, &i, &q);
            if (i != lora_resample_dot_c(history.i + j, taps) || q != lora_resample_dot_c(history.q + j, taps))
                return 0;
        }
    }
    return 1;
}

#define LIVE_BW_HZ ((float)bandwidth_hz)
#else
#define LIVE_BW_HZ LORA_BW_HZ
#endif

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "lora_platform.h"

#define TRACE(...) ((void)0)

#if LORA_RX_SPLIT && (LORA_RUNTIME_SF || LORA_SF == 8) && defined(LORA_ESP32)
/* Decoding runs on the application core and has no RF bank-switch deadline. */
#define RX_APP_CODE __attribute__((noinline, section(".lora_app")))
#else
#define RX_APP_CODE
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

_Static_assert(LORA_DEM_RING_CHIPS >= 16u * LORA_N, "ring too small for the SFD and sync look-back");
/* Keep additional symbols per phase in the reserved bank. The remaining
 * space holds input slots and interpolation buffers outside the SDK heap. */
#if LORA_RUNTIME_SF
#define RX_HISTORY_EXTRA (9u * 256u)
#elif LORA_RX_PRECISION && LORA_SF == 8
#if LORA_RX_SPLIT
#define RX_HISTORY_EXTRA (9u * LORA_N)
#else
#define RX_HISTORY_EXTRA (13u * LORA_N)
#endif
#else
#define RX_HISTORY_EXTRA 0u
#endif
#if LORA_RUNTIME_SF
static struct {
    unsigned sf, fft_cycles, contexts, fft_slots, fft_bytes, history;
    int n;
} rx_profile = { .sf = LORA_SF };
#define RX_N (rx_profile.n)
#define RX_SF (rx_profile.sf)
#define RX_HISTORY_CHIPS (rx_profile.history)
#else
#define RX_N LORA_N
#define RX_SF LORA_SF
#define RX_HISTORY_CHIPS (LORA_DEM_RING_CHIPS + RX_HISTORY_EXTRA)
#endif
#define RX_LEAD_CHIPS(preamble) LORA_LEAD_CHIPS_SF(preamble, RX_SF, RX_N)
#define RX_BIN(bin) ((unsigned)(bin) & (RX_N - 1u))


/*
 * Deviations from the whole-buffer reference decoder, each a value switch
 * (0 = reference behavior, 1 = the deviation) the audit builds both ways
 * under sanitizers (docs/AUDIT.md). The defaults are what ships.
 */

/* 1: drop the DC estimate entirely. */
#ifndef LORA_DC_NONE
#define LORA_DC_NONE 0
#endif
/* Scale of the FIR output into the int8 ring; 1.0 keeps full resolution but
 * clamps more, smaller values buy headroom at integer precision. */
#ifndef LORA_RING_SCALE
#define LORA_RING_SCALE 0.6f
#endif
/* 1: candidates as in the reference decoder (phase 0 with all offsets, then
 * phase 1); 0: the phases interleave and phase 1 gets its natural lam0-0.5
 * first. */
#ifndef LORA_CAND_REFERENCE_ORDER
#define LORA_CAND_REFERENCE_ORDER 1
#endif
/* 1: decode a candidate on past a bad header (the header parities alone
 * cannot reject it, so the payload windows are spent). */
#ifndef LORA_NO_HEADER_ABORT
#define LORA_NO_HEADER_ABORT 0
#endif
/* 1: circular mean of the preamble fractional peak positions (relative to
 * the first measurement, wrapped) so fractions on either side of a bin keep
 * their small true difference; 0 is the audited plain mean, which cancels
 * them near a bin boundary (docs/AUDIT.md). */
#ifndef LORA_LAMBDA_CIRCULAR
#define LORA_LAMBDA_CIRCULAR 1
#endif
/* 1: the fractional timing offset from the phase the dechirped preamble tone
 * advances between the two halves of each window (lora_chip_window_off), 0:
 * from the parabolic interpolation of the magnitude peak. The decimation
 * filter notches the chirp where it sweeps through its transition band, which
 * puts symbol-dependent sidebands next to the dechirped peak - twice the
 * ideal kernel at a bin's distance - and the three-point parabola on the
 * magnitudes cannot read a position from that: on ideal noiseless frames a
 * tone 0.10 bin off centre read -0.09 +- 0.30, one at 0.40 read -0.37, and
 * lam0 0.27..0.46 for true offsets of 0.06..0.44 chips. The phase estimator
 * reads the same frames at 0.06 .. 0.39 (docs/AUDIT.md). With it the first
 * candidate is the frame's own decimation grid: ring 1 when the tone sits
 * nearer its instants (|lam0| > 0.25), with the rotation lam0 + 0.5. */
#ifndef LORA_TIMING_PHASE
#define LORA_TIMING_PHASE 1
#endif
/* 1: a symbol is the argmax of its window; 0: the rounded parabolic position
 * of the peak. With the tone centred by the rotation the argmax is right
 * where the interpolation is not: on ideal noiseless frames 17..27 % of the
 * symbols read wrong that way for most sub-sample timings. */
#ifndef LORA_SYMBOL_ARGMAX
#define LORA_SYMBOL_ARGMAX 1
#endif
/* 1: timing and carrier offset separated the way the reference receivers do
 * it (gr-lora_sdr, LoRaPHY - Bernier et al.). The preamble up-chirps give
 * the tone T = f - u, the SFD's first down-chirp D = f + u: u is where the
 * frame starts relative to the decoder's chip grid, f the carrier offset in
 * bins. The detector's grid sits where the preamble tone is zero, u = f:
 * with a carrier offset the frame does not start there. The old flow took
 * that grid for the frame (a +-3 chip search cannot see 10 or 20 chips), so
 * at +-20 kHz every payload window stood 10..20 chips off its symbol and
 * lambda mixed the carrier's fraction with the timing. Here the grid moves
 * by round(u) - the SFD is measured once more on the realigned window,
 * because one that runs into the second down-chirp reads u up to half a
 * chip off - the decimation ring within 0.25 chip of the frame is taken,
 * and the whole carrier offset, integer part included, comes off the symbol
 * values instead of off the timing. No sync search: the header parities and
 * the CRC are the check. Candidates: the other ring, the two branches of the
 * SFD's 64-bin ambiguity, half-bin and one-bin offsets. 0: the flow the
 * decoder was audited with (SFD check, sync search, lambda from the
 * preamble, the carrier offset absorbed by the timing). */
#ifndef LORA_SYNC_BERNIER
#define LORA_SYNC_BERNIER 1
#endif

/* CR 4/5 has one parity bit. Preserve the nearest-bin alternatives at
 * marginal symbol decisions so the parity can correct the least certain
 * bit, with the payload CRC still required to accept the frame. */
#ifndef LORA_SOFT_CR1
#if defined(ESPDR_STANDARD_PHY) && LORA_SYNC_BERNIER
#define LORA_SOFT_CR1 1
#else
#define LORA_SOFT_CR1 0
#endif
#endif

#define LORA_CR1_ERASURES (LORA_SPECTRAL_RX && LORA_SOFT_CR1)

/* Independent switches for the precision streaming receiver. */
#ifndef LORA_RX_FOLLOW_DC
#define LORA_RX_FOLLOW_DC (LORA_RX_PRECISION && !LORA_DC_NONE)
#endif
#ifndef LORA_RX_JOINT_SYNC
#define LORA_RX_JOINT_SYNC LORA_RX_PRECISION
#endif
#ifndef LORA_RX_VERIFY_SUFFIX
#define LORA_RX_VERIFY_SUFFIX LORA_RX_SOFT_FEC
#endif
#ifndef LORA_RX_PHASE_LENGTH
#define LORA_RX_PHASE_LENGTH LORA_RX_PRECISION
#endif
#ifndef LORA_RX_SHORT_TRACK
#define LORA_RX_SHORT_TRACK (LORA_RX_PRECISION && SPECTRAL_PHASE)
#endif
#ifndef LORA_RX_IMPULSE
#define LORA_RX_IMPULSE (LORA_RX_PRECISION && SPECTRAL_PHASE)
#endif
#ifndef LORA_RX_SYNC_TAIL
#define LORA_RX_SYNC_TAIL (LORA_RX_REFINE_SYNC && SPECTRAL_PHASE)
#endif
#ifndef LORA_RX_COHERENT
#define LORA_RX_COHERENT (LORA_RX_IMPULSE && LORA_RX_SOFT_FEC && LORA_RX_Q15)
#endif
#ifndef LORA_RX_REFINE_SYNC
#define LORA_RX_REFINE_SYNC (LORA_RX_JOINT_SYNC && SPECTRAL_PHASE)
#endif
#ifndef LORA_RX_WEAK_CR1
#define LORA_RX_WEAK_CR1 (LORA_RX_PRECISION && LORA_CR1_ERASURES)
#endif

#ifndef LORA_RX_SOFT_FEC
#define LORA_RX_SOFT_FEC (LORA_RX_PRECISION && LORA_CR1_ERASURES)
#endif
#ifndef LORA_RX_FEC_BITS
#define LORA_RX_FEC_BITS 4u
#endif

#if LORA_DETECT_AC
#define AC_BLK 8u      /* chips per block sum */
#define AC_WIN (LORA_N / AC_BLK) /* blocks per window, one symbol */
#define AC_LOW 2u      /* evaluations in a row below the re-arm level that re-arm */
/* Windows a trigger may cost without a chain: 24 * 32 = 768 chips, the rest
 * of an 8-symbol preamble after the pre-detector has fired. A quiet window
 * with a cold metric ends a trigger earlier (detect_step). */
#define AC_MAX_WINDOWS 24u
/* Below this (|S| / E)^2 in Q8 the pre-detector re-arms: a trigger disarms
 * it until the train is over, so a frame it is still inside does not fire it
 * again at once. Three quarters of the fire level. */
#define AC_REARM2_Q8 ((LORA_AC_TH2_Q8 * 9u + 8u) / 16u)
#endif

enum { P_SCANBACK, P_SFD, P_SYNC, P_LAMBDA, P_SFD2, P_SFD_VERIFY, P_SYNC_VERIFY,
       P_FIND_SYNC, P_CLOCK, P_SYMBOLS, P_PHASE_CHECK, P_DC_CHECK, P_PREFIX };
#if LORA_SYNC_BERNIER
#define P_AFTER_SCAN P_LAMBDA /* the preamble tone first: the SFD alone cannot tell timing from carrier */
/* the preamble tone is kept whole, modulo the FFT span, where the audited flow keeps its fraction */
#define LORA_TONE_WRAP ((float)RX_N)
#else
#define P_AFTER_SCAN P_SFD
#define LORA_TONE_WRAP 1.0f
#endif
_Static_assert(!LORA_SYNC_BERNIER || LORA_LAMBDA_CIRCULAR, "a whole tone needs the circular mean");

#ifdef ESPDR_STANDARD_PHY
#define SLOTS 4u
#else
#define SLOTS 2u
#endif
#define SLOT_SAMPLES 256u
#if LORA_RX_PRECISION
#define SLOT_PAIR_BYTES 4u
#define INPUT_SCALE (1u << LORA_INPUT_FRAC_BITS)
#define FEED_FRAC_BITS LORA_INPUT_FRAC_BITS
#else
#define SLOT_PAIR_BYTES 2u
#define FEED_FRAC_BITS 6u
#endif
#define SLOT_FREE 0xFFFFFFFFu
#if LORA_SPECTRAL_RX
_Static_assert(!LORA_DETECT_AC && LORA_FFTN == LORA_N && LORA_SYNC_BERNIER,
               "spectral RX uses full, ungated FFT windows and Bernier synchronization");
#define STRIDE RX_N
#define SPECTRAL_DEPTH 4u
#define SPECTRAL_POWER_ONE 128u
#define SPECTRAL_MIN_PEAK (5u * SPECTRAL_POWER_ONE / 2u)
/* Power relative to the local FFT floor. The coarse sync search is
 * followed by verification on the aligned grid. */
#define SPECTRAL_SYNC_SEARCH_POWER 7.0f
#define SPECTRAL_SCANBACK_POWER 10.0f
#define SPECTRAL_SFD_FIRST_POWER 16.0f
#define SPECTRAL_SFD_RETRY_POWER 10.0f
#define SPECTRAL_PHASE LORA_FFT_AES3
#if SPECTRAL_PHASE && defined(LORA_RX_CFO_BRANCH) && LORA_RX_PRECISION
#define RX_OUTER_BAND 1
#else
#define RX_OUTER_BAND 0
#endif
#define RX_PHASE_RETRY (LORA_RX_COHERENT && SPECTRAL_PHASE && LORA_SYNC_BERNIER && LORA_SPECTRAL_RX)
#define RX_PAIR_RETRY (RX_PHASE_RETRY && LORA_RX_SYNC_TAIL && LORA_RX_REFINE_SYNC)
#define RX_PREFIX_RETRY (RX_PAIR_RETRY && LORA_RX_Q15 && LORA_RX_IMPULSE)
#if RX_PAIR_RETRY
enum { PAIR_AFTER_SEARCH = 1u, PAIR_AFTER_SYNC = 2u };
#define DEFERRED_PAIR (rx->probe_sync.deferred)
#else
#define DEFERRED_PAIR 0
#endif
#if RX_PHASE_RETRY
enum { PHASE_RETRY = 15u, DC_RETRY, TRACK_DC_RETRY, ALIGNED_RETRY, PREFIX_RETRY };  /* after 14 ordinary grids and optional fine rotation */
#endif
#define CLOCK_CHIRPS 16u
/* Range of the automatic model, in chips per symbol. */
#define CLOCK_RANGE (0.0001f * RX_N)
/* SF8 accumulates twice the timing error per symbol at the same ppm. The gain is a
 * trade: a fast loop closes on 100 ppm within a frame, a slow one jitters less on a
 * weak signal when the error is small. On recorded air frames with added noise
 * (2026-12-11, SF8 / BW125, 255 B) 0.020 lost frames near zero error at -3 dB where
 * the stock loop lost none, and 0.012 kept that parity while still decoding at
 * +/-90 ppm where the stock loop decoded nothing. */
#define CLOCK_TIMING_GAIN (RX_SF == 8 ? 0.012f : 0.008f)
#else
#define STRIDE (LORA_N / 4u)
#endif
#define FEED_STEP 32u /* samples between two budget checks */
#define SCANBACK_MAX 16u
#if LORA_DETECT_AC
#define CHAIN_NEED(preamble) (LORA_AC_CHAIN)
#else
#define CHAIN_NEED(preamble) (4u * ((preamble) - 2u))
#endif
/* The final block can include up to SF-1 padding nibbles. */
#define NIB_MAX (LORA_MAX_NIBBLES + LORA_STORAGE_SF - 1u)

#if LORA_SPECTRAL_RX
#if LORA_RUNTIME_SF
#define RX_CANDIDATES (rx_profile.contexts)
#define RX_CANDIDATE_STORAGE 6u
#else
#define RX_CANDIDATES (LORA_SF == 8 ? 2u : 6u)
#define RX_CANDIDATE_STORAGE RX_CANDIDATES
#endif
#define RX_PROBES 128u
#else
#define RX_CANDIDATES 1u
#endif

#if LORA_RX_Q15
typedef int16_t rx_coeff_t;
#define RX_UP RX_DSP.q_up
#define RX_DOWN RX_DSP.q_down
#define RX_ROT_Q15(c) ((c)->rot)
#else
typedef float rx_coeff_t;
#define RX_UP RX_DSP.up
#define RX_DOWN RX_DSP.down
#define RX_ROT_Q15(c) ((c)->q_rot)
#endif

enum saved_frame_kind { SAVE_NONE, SAVE_NO_CRC, SAVE_REPAIRED };

struct rx_candidate {
    unsigned pending, stage, phase, cand, phase_first;
#if RX_OUTER_BAND
    unsigned opposite_phase;
#endif
    uint32_t t_app, t_app0;
    float lam, lam0, lam_ref, cfo_hz, snr_db, quality;
#if LORA_SYNC_BERNIER
    /* where the frame starts: tone T of the preamble windows on the decoder's
     * grid t_grid, the SFD tone D, the timing u (chips from that grid to the
     * frame) and the carrier offset fc (bins); the grid's integer move a and
     * what is left of u, e; phase_first is then the chosen ring; the tone's
     * integer part, taken off every symbol value; the frame's first chip */
    float tone, u, fc, a, e;
    int s;
    unsigned symoff;
    uint32_t t_grid, t_frame;
#endif
    float cand_score, best_cand_score;
    float best_no_crc_header_score;
    /* Mandatory-CRC and optional-CRC modes never need both at once. */
    lora_result saved_frame;
    uint32_t saved_end;
    enum saved_frame_kind saved_kind;
    unsigned saw_crc_header, best_no_crc_symbols;
    float header_score;
#if LORA_SPECTRAL_RX
    unsigned phase_probe, phase_probe_header;
    float phase_probe_score;
#endif
#if RX_PHASE_RETRY
    int dc_q5[2]; /* local to a replay, never shared across candidates */
#elif !LORA_SYNC_BERNIER
    int off, best_off;
    float best_q;
#endif
    unsigned lam_r, sym_i, collected, nib_len, need, cr, plen, has_crc, first;
    /* Clock estimation finishes before the first header nibble is stored.
     * Decoder retries restart at the header, never at P_CLOCK. */
    union {
#if LORA_RX_SYNC_TAIL
        struct {
            union { float sync; unsigned first_verified; };
            union { float line; float review_ratio; };
            float first;
            unsigned step, confirmed;
#if RX_PAIR_RETRY
            float pair_score;
            uint32_t pair_start;
            unsigned deferred;
#endif
#if LORA_RX_COHERENT
            float fold[8][2];
            int energy;
            unsigned aligned_sfd;
#endif
        } probe_sync; /* P_FIND_SYNC through P_SYNC_VERIFY */
#endif
#if RX_PREFIX_RETRY
        /* P_PREFIX runs between failed attempts. Its 504-byte scratch
         * is dead before either sync folding or header decoding. */
        union rx_prefix {
            float lines[7][9][2];
            float down[93]; /* +/- floor(0.18 * 256) and DC */
        } prefix;
#endif
        uint8_t nib[NIB_MAX];
#if SPECTRAL_PHASE
        float clock_phase[CLOCK_CHIRPS][2];
#endif
    };
#if LORA_SOFT_CR1
    float soft_ratio[LORA_STORAGE_SF];
    unsigned soft_bit[LORA_STORAGE_SF];
#endif
    union {
        float preamble_snr[7];  /* P_LAMBDA only */
        unsigned syms_acc[8];  /* P_SYMBOLS only */
    };
#if LORA_RUNTIME_SF
    rx_coeff_t *rot;
#if !LORA_RX_Q15
    int16_t *q_rot;
#endif
#else
    rx_coeff_t rot[2 * LORA_N];
#if LORA_FFT_AES3 && !LORA_RX_Q15
    int16_t q_rot[2 * LORA_N];
#endif
#endif
#if LORA_SPECTRAL_RX
    unsigned acquisition_bin, sfd_bin, sfd_phase, sync_index;
    union {
        unsigned sfd_symbol; /* 0 normally, 1 if the first downchirp failed */
        unsigned weak_downchirp; /* set after SFD verification */
    };
    union {
        unsigned bridged; /* P_SCANBACK through P_SFD */
        uint32_t sfd_next; /* P_SFD_VERIFY */
        unsigned sync_review; /* P_SYNC_VERIFY */
        unsigned aligned_retry_ok; /* from P_DC_CHECK to last replay */
    };
    uint32_t sync_scan, observed_start;
    unsigned lead;
    union {
        unsigned quiet;       /* P_FIND_SYNC */
        uint32_t other_sfd;   /* opposite downchirp on the aligned grid */
    };
    unsigned observed;
    union {
        unsigned sync_previous; /* P_FIND_SYNC */
        unsigned fec_sync_ok;   /* P_SYNC_VERIFY through P_SYMBOLS */
    };
    union {
        float preamble_noise; /* used through P_SFD */
#if LORA_RX_IMPULSE
        unsigned impulse_floor; /* P_SYMBOLS only */
#endif
        float first_sync_ratio; /* used in P_SYNC_VERIFY */
    };
#if SPECTRAL_PHASE
    float phase_cfo, phase_rotation;
    unsigned phase_cfo_known;
    union {
        unsigned clock_index; /* P_CLOCK and P_PREFIX */
        unsigned short_retry; /* P_SYMBOLS */
    };
    float clock_up, clock_delay, clock_ref, clock_rot;
    float timing_adjust, timing_rate, tone_adjust, tone_rate;
    unsigned clock_tracking, clock_high_confidence;
    unsigned fixed_clock_reserved;
    unsigned fixed_clock;
#endif
#endif
};

#if LORA_SPECTRAL_RX
struct rx_probe {
    uint32_t window;
    uint16_t bin, score;
#if SPECTRAL_PHASE
    float cfo; /* NaN when the four acquisition spectra give no coherent estimate. */
#endif
};

struct rx_pipeline_storage {
#if LORA_RUNTIME_SF
    struct rx_probe probes[RX_PROBES];
    struct rx_candidate candidates[];
#else
    struct rx_candidate candidates[RX_CANDIDATES];
    struct rx_probe probes[RX_PROBES];
#endif
};

#if LORA_RX_SPLIT
_Static_assert(SPECTRAL_PHASE, "split RX requires the complex acquisition FFT");
#if LORA_RUNTIME_SF
#define RX_FFT_QUEUE (rx_profile.fft_slots)
struct rx_fft_window {
    uint32_t start;
    _Alignas(16) int16_t bins[];
};
#else
#define RX_FFT_QUEUE (LORA_SF == 8 ? 2u : 6u)
struct rx_fft_window {
    _Alignas(16) int16_t bins[2u * LORA_N];
    uint32_t start;
};
#endif

/* Core 1 captures and decimates ADC samples, then computes acquisition FFTs.
 * Core 0 prepares the chip phases, searches spectra and decodes. With a full
 * FFT FIFO, the next window waits in chip history until a slot is released. */
struct rx_frontend {
    uint32_t produced, consumed;
    uint32_t work_epoch;
    uint32_t scan, scan_gap, skipped, windows, step_max, flip_late_max, gain_step_max;
    uint32_t input_end, input_done, input_read;
    uint32_t chip_version, chip_end, chip_pos, chip_limit, gap_at;
#if LORA_AGC
    uint32_t gain_request, gain_applied, gain_seq;
    unsigned decoder_busy, gain_pending;
#endif
};
static struct rx_frontend rx_frontend;
#endif

struct spectral_workspace {
#if !LORA_RUNTIME_SF && (LORA_SF != 8 || !LORA_RX_SPLIT)
    lora_dsp_t dsp;
#endif
    unsigned probe_read, probe_count;
    uint32_t probe_lost, probe_peak;
    /* Q7 power relative to the mean bin. Its maximum is LORA_N. */
    uint16_t spectrum[SPECTRAL_DEPTH][LORA_STORAGE_N];
#if SPECTRAL_PHASE
    int16_t bins[SPECTRAL_DEPTH][2u * LORA_STORAGE_N];
    float energy[SPECTRAL_DEPTH];
#endif
    uint32_t next_probe[LORA_STORAGE_N];
    unsigned spectra, spectrum_head, next_candidate;
    uint32_t history_start;
    lora_result results[LORA_KEEP];
    uint8_t slots[SLOTS][SLOT_PAIR_BYTES * SLOT_SAMPLES];
    float power[LORA_STORAGE_N];
    /* The decoder gathers either a direct window or two interpolation
     * inputs. Core 1 has its own independent gather on the stack. */
    union {
#if LORA_RX_COHERENT
        int16_t phase_bins[2u * LORA_STORAGE_N]; /* after gathering the input */
#endif
        int8_t window_seam[2u * LORA_STORAGE_N];
#if SPECTRAL_PHASE
        int8_t clock_seam[2][2u * (LORA_STORAGE_N + 2u)];
#endif
    };
#if SPECTRAL_PHASE
    int8_t clock_corrected[2u * LORA_STORAGE_N];
#endif
#if RX_HISTORY_EXTRA && !LORA_RUNTIME_SF
    _Alignas(16) int8_t history_tail[2][2u * RX_HISTORY_EXTRA];
#endif
};

#if defined(LORA_ESP32) && defined(ESPDR_RX_THREE_BANKS)
#ifdef ESPDR_RX_HEAP
static uint8_t *rx_arena, *phase1;
#define SPECTRAL_WORK_BASE ((uintptr_t)rx_arena)
#else
/* The SDK keeps capture and TX in banks 0..2. Use the reserved lower part
 * of bank 3, below the ROM data and boot stacks in its upper addresses. */
#define SPECTRAL_WORK_BASE (CAPTURE_BANK_BASE + 3u * CAPTURE_BANK_BYTES)
_Static_assert(SPECTRAL_WORK_BASE + sizeof(struct spectral_workspace) <= ROM_STACK_BASE,
               "spectral workspace overlaps the ROM stacks");
#endif
#define spectral_work (*(struct spectral_workspace *)SPECTRAL_WORK_BASE)
/* Offsets within the aligned allocation, or the legacy bank 3 workspace. */
#define RX_PIPELINE_OFFSET ((sizeof(struct spectral_workspace) + 15u) & ~15u)
#define RX_PIPELINE_START (SPECTRAL_WORK_BASE + RX_PIPELINE_OFFSET)
#define rx_pipeline (*(struct rx_pipeline_storage *)RX_PIPELINE_START)
#if LORA_RUNTIME_SF
/* The profiles run exclusively. Share the arena between the extra SF8
 * history and the larger SF6/7 context pool. Keep FFT outputs 16-byte aligned. */
#define RX_ALIGN(addr) (((addr) + 15u) & ~15u)
#if LORA_RX_Q15
#define RX_ROT_BYTES(n) (2u * (n) * sizeof(rx_coeff_t))
#else
#define RX_ROT_BYTES(n) (2u * (n) * (sizeof(float) + sizeof(int16_t)))
#endif
#define RX_CONTEXT_END(count) (RX_PIPELINE_OFFSET + sizeof(struct rx_pipeline_storage) + \
                               (count) * sizeof(struct rx_candidate))
#define RX_FFT_BYTES(n) (sizeof(struct rx_fft_window) + 2u * (n) * sizeof(int16_t))
#define RX_FFT_START(n, count, history) RX_ALIGN(RX_CONTEXT_END(count) + (count) * RX_ROT_BYTES(n) + 4u * (history))
#define RX_BYTES(n, count, extra) (RX_FFT_START(n, count, extra) + (count) * RX_FFT_BYTES(n))
#define RX_BYTES_7 RX_BYTES(128u, 6u, 0u)
#define RX_BYTES_8 RX_BYTES(256u, 2u, RX_HISTORY_EXTRA)
#ifdef LORA_COMPACT_SF7
#if LORA_SF != 7
#error Compact receiver requires SF7
#endif
#define RX_ARENA_BYTES RX_BYTES(128u, 2u, 0u)
#else
#define RX_ARENA_BYTES (RX_BYTES_7 > RX_BYTES_8 ? RX_BYTES_7 : RX_BYTES_8)
#endif
#ifndef ESPDR_RX_HEAP
_Static_assert(SPECTRAL_WORK_BASE + RX_ARENA_BYTES <= ROM_STACK_BASE, "workspace overlaps ROM stacks");
#endif
static uintptr_t rx_fft_start;
static int8_t *history_tail[2];
#define RX_HISTORY_TAIL history_tail
static inline struct rx_fft_window *fft_window(unsigned index)
{
    return (struct rx_fft_window *)(rx_fft_start + index * rx_profile.fft_bytes);
}
#else
#define RX_WORK_END (RX_PIPELINE_START + sizeof(struct rx_pipeline_storage))
#if LORA_RX_SPLIT
#define RX_WINDOWS_START ((RX_WORK_END + 15u) & ~15u)
#define RX_FFT_WINDOWS ((struct rx_fft_window *)RX_WINDOWS_START)
_Static_assert(RX_WINDOWS_START + RX_FFT_QUEUE * sizeof(struct rx_fft_window) <= ROM_STACK_BASE,
               "LoRa FFT FIFO overlaps ROM stacks");
#else
_Static_assert(RX_WORK_END <= ROM_STACK_BASE, "LoRa candidates overlap ROM stacks");
#endif
#endif
#else
#if LORA_RUNTIME_SF
#error "Runtime profiles require the SDK's reserved spectral bank"
#endif
static struct spectral_workspace spectral_work;
static struct rx_pipeline_storage rx_pipeline;
#if LORA_RX_SPLIT
static struct rx_fft_window RX_FFT_WINDOWS[RX_FFT_QUEUE];
#endif
#endif
#if !LORA_RUNTIME_SF && LORA_RX_SPLIT
static inline struct rx_fft_window *fft_window(unsigned index)
{
    return &RX_FFT_WINDOWS[index];
}
#endif
#if !LORA_RUNTIME_SF
#define RX_HISTORY_TAIL spectral_work.history_tail
#endif
#if LORA_RUNTIME_SF || (LORA_SF == 8 && LORA_RX_SPLIT)
#ifdef ESPDR_RX_HEAP
static lora_dsp_t *spectral_dsp;
#define RX_DSP (*spectral_dsp)
#else
static lora_dsp_t spectral_dsp;
#define RX_DSP spectral_dsp
#endif
#else
#define RX_DSP spectral_work.dsp
#endif
#define RX_CONTEXTS rx_pipeline.candidates
#define RX_SLOTS spectral_work.slots
#define RX_RESULTS spectral_work.results
#define mag spectral_work.power
#define win_gather spectral_work.window_seam
#endif

struct demod_state {
    unsigned enabled, preamble, require_crc;
#if !LORA_SPECTRAL_RX
    lora_dsp_t dsp;
#define RX_DSP dm.dsp
#endif

    int8_t *ring[2];
    uint32_t write_abs; /* chip samples since begin; both phases share it */
    uint32_t scan_abs;  /* next detector window */
#if LORA_RX_SPLIT
    unsigned split, backend_stage, backend_idle;
    uint32_t input_gap, backend_epoch;
#endif
#if RX_HISTORY_EXTRA
    unsigned history_pos; /* next write, independent of wrap in the absolute timestamp */
#endif

#if LORA_FEED_FIXED
    /* feed: the last 32 samples at 250 ksps, one int32 word each (I in the
     * low half, Q in the high half, Q(FEED_FRAC_BITS)); sample k lies at k & 31 and again
     * 32 words later, so the filter reads one straight run backwards. The
     * vector unit reads whole 16-byte vectors, up to eight words past the
     * run: the last eight words are padding (LORA_FEED_PIE). */
    int32_t hist[72];
#if RX_OUTER_BAND
    int quadrature, pair_energy;
    unsigned wide_windows;
#endif
    int32_t ftap[LORA_DEC_TAPS]; /* the FIR taps, Q15, both halves alike */
    int32_t dc_i, dc_q;          /* the DC estimate from the first 1024 samples */
#if LORA_RX_PRECISION
    int32_t min_i, max_i, min_q, max_q;
#if LORA_RX_FOLLOW_DC
    int32_t residual_i, residual_q;
    unsigned follow_dc, dc_activity, dc_ready, dc_samples;
#endif
    unsigned compact_history;
    uint32_t cs8_overrange, history_clipped;
#endif
#else
    /* feed: the last 32 samples at 250 ksps */
    float hist[64];
    float dc_i, dc_q;
#endif
    uint32_t feed_k;
#if LORA_AGC
    uint32_t agc_k; /* samples since the gain law's last block */
    unsigned dc_k;  /* 1024 estimates DC, 1025 freezes the history scale */
    uint16_t slot_adc_checked[SLOTS], slot_adc_rails[SLOTS];
#endif

#if LORA_DETECT_AC
    /* pre-detector: window and block sums (see ac_chip) */
    int32_t ac_sr, ac_si, ac_se;
    int32_t ac_pr[AC_WIN], ac_pi[AC_WIN], ac_pe[AC_WIN];
    int32_t ac_br, ac_bi, ac_be;
    /* the same for the chips themselves, to take their window mean out */
    int32_t ac_xr, ac_xq;                     /* window sums of the chips */
    int32_t ac_pxr[AC_WIN], ac_pxq[AC_WIN];   /* per block */
    int32_t ac_yr[AC_WIN], ac_yq[AC_WIN];     /* the window sums AC_WIN blocks back */
    int32_t ac_ye[AC_WIN];                    /* and the window energy AC_WIN blocks back */
    int32_t ac_bxr, ac_bxq;                   /* running block sums */
    uint32_t ac_trig_windows;
    unsigned ac_run, ac_low, ac_armed, ac_trig;
    unsigned ac_hot;                          /* the last evaluation sat above the fire level */
#endif

    /* slots: one per unit parity, written by the producing core; the consumer
     * picks by sequence, so a dropped unit cannot wedge the pipeline */
    volatile uint32_t slot_seq[SLOTS];
    volatile uint32_t slot_len[SLOTS];
#if !LORA_SPECTRAL_RX
    uint8_t slot[SLOTS][SLOT_PAIR_BYTES * SLOT_SAMPLES];
#define RX_SLOTS dm.slot
#endif
#if LORA_RX_PRECISION
    uint8_t slot_frac[SLOTS]; /* zero for CS8, otherwise 1 + CS16 fractional bits */
#endif
    uint32_t next_seq;
    unsigned feed_slot; /* the slot being drained */
    uint32_t slot_pos; /* samples of the unit being fed */

    /* budget */
    uint32_t budget_unit;
    uint32_t allowance;
    uint32_t cycles, pump_max, step_max, windows;
#ifdef LORA_PUMP_PAYLOAD_CYCLES
    uint32_t poll_payload_max;
#endif
    float ratio_max;

    /* detector */
    long chain;
    unsigned chain_d;
    uint32_t chain_start;
    float chain_q, chain_ratio;

#if !LORA_SPECTRAL_RX
    struct rx_candidate candidates[RX_CANDIDATES];
#endif

#if LORA_SPECTRAL_RX
    uint32_t result_sync[LORA_KEEP];
    uint32_t last_crc_end;
#else
    lora_result results[LORA_KEEP];
#define RX_RESULTS dm.results
#endif
    unsigned results_n;
    uint32_t stat[LORA_STAT_COUNT];
};
#ifdef ESPDR_RX_HEAP
static struct demod_state *demod;
#define dm (*demod)
#else
static struct demod_state dm;
#endif

#if LORA_SPECTRAL_RX
#ifdef ESPDR_RX_HEAP
static struct rx_candidate *rx;

/* Called once before starting the second core. No allocator in the hot path. */
void lora_allocate_rx(void *(*allocate)(unsigned))
{
    rx_arena = allocate(RX_ARENA_BYTES);
    demod = allocate(sizeof(*demod));
    stream_ram = allocate(LORA_DEM_RING_RAM_BYTES);
    phase1 = allocate(LORA_DEM_RING_BYTES);
    spectral_dsp = allocate(sizeof(*spectral_dsp));
    rx = &RX_CONTEXTS[0];
}
#else
static struct rx_candidate *rx = &RX_CONTEXTS[0];
#endif
#else
#define RX_CONTEXTS dm.candidates
static struct rx_candidate *const rx = &RX_CONTEXTS[0];
#endif

#if LORA_CR1_ERASURES
/* A CR 4/5 interleave block places one bit of each parity row in each
 * symbol. A single erased symbol is recoverable when the other four are
 * sound. Retain only bounded, suspect blocks and try their alternative
 * bytes after the usual CRC fails. Keep this out of the ROM-stack bank. */
enum { RX_ERASURE_PATCHES = 4 };
struct rx_erasure_patch {
    uint32_t delta;       /* one four-bit XOR per deinterleaved row */
    uint16_t first;       /* first row in the frame's nibble array */
};

#if LORA_RX_COHERENT
struct rx_vector { float x, y; };
#endif

static struct rx_erasures {
    float total, loudest, peak;
#if LORA_RX_COHERENT
    struct rx_vector phase, advance;
    float lock;
    unsigned coherent; /* 0: magnitudes, 1: protected suffix, 2: joint symbol retry */
#endif
    unsigned symbol, count;
    union {
        unsigned tail_unconfirmed;
        unsigned invalid_column; /* separate retry, no erasure patches */
    };
#if LORA_RX_WEAK_CR1
    unsigned tail_syndrome;
    float weakest_peak, weakest_energy;
    uint8_t flip[5][3], loss[5][3];
    unsigned weakest, weak_count;
    struct rx_erasure_patch weak[RX_ERASURE_PATCHES];
#endif
#if LORA_RX_SOFT_FEC
    uint8_t reliability[8][8]; /* deinterleaved row, transmitted column */
    unsigned corrected_bits, bad_tail;
#endif
    struct rx_erasure_patch patches[RX_ERASURE_PATCHES];
} erasures[RX_CANDIDATE_STORAGE];

static inline struct rx_erasures *current_erasures(void)
{
    return &erasures[rx - RX_CONTEXTS];
}

#endif

static void feed_init(void);

#if LORA_RUNTIME_SF
static void configure_profile(unsigned sf, uint8_t sync_word)
{
    unsigned n = 1u << sf;
#ifdef LORA_COMPACT_SF7
    unsigned count = 2u;
#else
    unsigned count = sf == 8u ? 2u : 6u;
#endif
    unsigned extra = sf == 8u ? RX_HISTORY_EXTRA : 0u;
#ifdef ESPDR_RX_HEAP
    /* Measured RF FFT maxima ~2.9/5.6/11.2 kcycles. The caller retains
     * a separate hard guard for the ADC bank switch. */
    static const unsigned fft_cycles[] = {4600u, 7800u, 13200u};
#else
    static const unsigned fft_cycles[] = {7400u, 11000u, 14500u};
#endif
    rx_profile.sf = sf;
    rx_profile.n = (int)n;
    rx_profile.contexts = count;
    rx_profile.history = LORA_DEM_RING_CHIPS + extra;
    rx_profile.fft_cycles = fft_cycles[sf - 6u];
    rx_profile.fft_slots = count;
    rx_profile.fft_bytes = RX_FFT_BYTES(n);

    uintptr_t rotation = SPECTRAL_WORK_BASE + RX_CONTEXT_END(count);
    for (unsigned i = 0; i < count; i++) {
        RX_CONTEXTS[i].pending = 0;
        RX_CONTEXTS[i].rot = (rx_coeff_t *)rotation;
#if !LORA_RX_Q15
        RX_CONTEXTS[i].q_rot = (int16_t *)(rotation + 2u * n * sizeof(float));
#endif
        rotation += RX_ROT_BYTES(n);
    }
    history_tail[0] = (int8_t *)rotation;
    history_tail[1] = history_tail[0] + 2u * extra;
    rx_fft_start = SPECTRAL_WORK_BASE + RX_FFT_START(n, count, extra);
    rx = &RX_CONTEXTS[0];
    lora_dsp_init_sf(&RX_DSP, dm.preamble, sync_word, sf);
}

unsigned lora_demod_sf(void)
{
    return RX_SF;
}

int lora_demod_set_sf(unsigned sf)
{
#ifdef LORA_COMPACT_SF7
    if (sf != 7u)
#else
    if (sf < 6u || sf > 8u)
#endif
        return 1;
    if (sf != RX_SF || RX_N == 0)
        configure_profile(sf, RX_DSP.sync_word ? RX_DSP.sync_word : 0x34u);
    return 0;
}
#endif

/* lambda offsets tried around the preamble estimate (the audited flow with
 * the parabolic lambda) */
#if !LORA_SYNC_BERNIER && !LORA_TIMING_PHASE
#if LORA_CAND_REFERENCE_ORDER
static const float dlam_ref[7] = { 0.0f, 0.5f, -0.5f, 1.0f, -1.0f, 1.5f, -1.5f };
#else
static const float dlam_tab[7] = { 0.0f, -0.5f, 0.5f, -1.0f, 1.0f, -1.5f, 1.5f };
#endif
#endif

/* ---- small helpers ------------------------------------------------------ */

/* Gathers a window that straddles the ring seam. Without it a window near
 * the end reads the next bytes raw: in the host build that is the other
 * phase's ring (same chips, half a sample earlier - near-identical data, so
 * the corruption hid), and in a smaller ring it is memory past the buffer. */
#if !LORA_SPECTRAL_RX
static float mag[LORA_FFTN];
static int8_t win_gather[2u * LORA_N];
#endif

static inline const int8_t *history_samples_at(const int8_t *ring, unsigned idx, unsigned count,
                                               int8_t *scratch)
{
    unsigned span = LORA_DEM_RING_CHIPS;
    const int8_t *next = ring;
#if RX_HISTORY_EXTRA
#if LORA_RUNTIME_SF
    if (RX_HISTORY_CHIPS > LORA_DEM_RING_CHIPS) {
#endif
        const int8_t *tail = RX_HISTORY_TAIL[ring == dm.ring[1]];
        if (idx >= span) {
            idx -= span;
            span = RX_HISTORY_CHIPS - LORA_DEM_RING_CHIPS;
            ring = tail;
        } else {
            next = tail;
        }
#if LORA_RUNTIME_SF
    }
#endif
#endif
    if (idx > span - count) {
        unsigned head = span - idx;
        memcpy(scratch, ring + 2u * idx, 2u * head);
        memcpy(scratch + 2u * head, next, 2u * (count - head));
        return scratch;
    }
    return ring + 2u * idx;
}

static inline unsigned history_index(uint32_t at, uint32_t end, unsigned pos)
{
#if RX_HISTORY_EXTRA
#if LORA_RUNTIME_SF
    if (RX_HISTORY_CHIPS == LORA_DEM_RING_CHIPS)
        return at & (LORA_DEM_RING_CHIPS - 1u);
#endif
    const unsigned span = LORA_DEM_RING_CHIPS + RX_HISTORY_EXTRA;
    return (pos + span - (end - at) % span) % span;
#else
    (void)end;
    (void)pos;
    return at % LORA_DEM_RING_CHIPS;
#endif
}

static inline const int8_t *history_samples(const int8_t *ring, unsigned at, unsigned count, int8_t *scratch)
{
#if RX_HISTORY_EXTRA
    return history_samples_at(ring, history_index(at, dm.write_abs, dm.history_pos), count, scratch);
#else
    return history_samples_at(ring, history_index(at, dm.write_abs, 0), count, scratch);
#endif
}

/* One dechirped window; leaves mag[] and returns the argmax. */
static inline unsigned window_samples(const int8_t *samples, const rx_coeff_t *ref, const rx_coeff_t *rot,
                                      float *off, unsigned hint, int16_t *spectrum)
{
#if LORA_RX_Q15
    unsigned k = lora_chip_window_prepared(&RX_DSP, samples, rot ? rot : ref, mag, off, hint, spectrum);
#elif SPECTRAL_PHASE
    unsigned k = spectrum ? lora_chip_spectrum_q15(&RX_DSP, samples, 0, ref, mag, spectrum)
                          : lora_chip_window_near(&RX_DSP, samples, 0, ref, rot, mag, off, hint);
#else
    (void)spectrum;
    unsigned k = lora_chip_window_near(&RX_DSP, samples, 0, ref, rot, mag, off, hint);
#endif
    LORA_COST_WINDOW();
    dm.windows++;
    return k;
}

static inline unsigned window_eval(const int8_t *ring, unsigned at, const rx_coeff_t *ref, const rx_coeff_t *rot,
                                   float *off, unsigned hint, int16_t *spectrum)
{
    return window_samples(history_samples(ring, at, RX_N, win_gather), ref, rot, off, hint, spectrum);
}

static unsigned window_near(const int8_t *ring, unsigned at, const rx_coeff_t *ref, const rx_coeff_t *rot,
                            float *off, unsigned hint)
{
    return window_eval(ring, at, ref, rot, off, hint, NULL);
}

static unsigned window_off(const int8_t *ring, unsigned at, const rx_coeff_t *ref, const rx_coeff_t *rot, float *off)
{
    return window_near(ring, at, ref, rot, off, RX_N);
}

static unsigned window(const int8_t *ring, unsigned at, const rx_coeff_t *ref, const rx_coeff_t *rot)
{
    return window_off(ring, at, ref, rot, 0);
}

/* peak / median of the last window, as with magnitudes: mag holds powers */
static float peak_ratio(unsigned k)
{
    return sqrtf(mag[k] / (lora_median_power(mag, RX_N) + 1e-12f));
}

static int ring_holds(uint32_t chip)
{
    return (uint32_t)(dm.write_abs - chip) < RX_HISTORY_CHIPS - 8u;
}

static unsigned packet_preamble(void)
{
#if LORA_SPECTRAL_RX
    return rx->lead;
#else
    return dm.preamble;
#endif
}

#ifdef GLORA_AIR14
#include "air14.h"
#endif

/* ---- public state ------------------------------------------------------- */

uint32_t lora_demod_stat(unsigned index)
{
    switch (index) {
#if LORA_SPECTRAL_RX
    case LORA_STAT_PROBE_LOST: return spectral_work.probe_lost;
    case LORA_STAT_PROBE_PEAK: return spectral_work.probe_peak;
#endif
#if LORA_RX_SPLIT
    case LORA_STAT_FRONTEND_MAX: return rx_frontend.step_max;
    case LORA_STAT_BANK_LATE_MAX: return rx_frontend.flip_late_max;
    case LORA_STAT_GAIN_STEP_MAX: return rx_frontend.gain_step_max;
    case LORA_STAT_ACQUISITION_WINDOWS: return rx_frontend.windows;
    case LORA_STAT_SCAN_SKIP: return dm.stat[index] + rx_frontend.skipped;
    case LORA_STAT_WINDOWS: return dm.windows + rx_frontend.windows;
#else
    case LORA_STAT_WINDOWS: return dm.windows;
#endif
    case LORA_STAT_CYCLES: return dm.cycles;
    case LORA_STAT_PUMP_MAX: return dm.pump_max;
    case LORA_STAT_STEP_MAX: return dm.step_max;
    case LORA_STAT_RATIO_MAX: return (uint32_t)(dm.ratio_max * 16.0f + 0.5f);
    default: return index < LORA_STAT_COUNT ? dm.stat[index] : 0;
    }
}

/* The bench hook of the record store (lora_demod.h). Volatile: set on core 0,
 * read in the pump on the other one. */
static void (*volatile record_hook)(const lora_result *f, unsigned slot);

void lora_demod_set_record_hook(void (*hook)(const lora_result *f, unsigned slot))
{
    record_hook = hook;
}

unsigned lora_demod_count(void)
{
#ifdef GLORA_AIR14
    if (air14_count()) return air14_count();
#endif
    return dm.results_n;
}

const lora_result *lora_demod_result(unsigned i)
{
#ifdef GLORA_AIR14
    if (air14_count()) return air14_result(i);
#endif
    return i < dm.results_n ? &RX_RESULTS[i] : 0;
}

unsigned lora_demod_active(void)
{
    return dm.enabled;
}

static LORA_IDLE_CODE void pack_result_metadata(const lora_result *f, uint8_t *meta)
{
    meta[0] = f->len;
    meta[1] = f->flags;
    meta[2] = (uint8_t)(uint16_t)f->snr_db_q2;
    meta[3] = (uint8_t)((uint16_t)f->snr_db_q2 >> 8);
    for (unsigned i = 0; i < 4; i++)
        meta[4 + i] = (uint8_t)((uint32_t)f->cfo_hz >> (8 * i));
    meta[8] = (uint8_t)f->quality_q4;
    meta[9] = (uint8_t)(f->quality_q4 >> 8);
    for (unsigned i = 0; i < 4; i++)
        meta[12 + i] = (uint8_t)(f->start_chip >> (8 * i));
}

LORA_IDLE_CODE void lora_result_pack(const lora_result *f, uint8_t rec[LORA_RECORD_BYTES])
{
    memset(rec, 0, LORA_RECORD_BYTES);
    if (f->len > 32u)
        return; /* Invalid placeholder keeps legacy record counts and leaves short frames intact. */
    memcpy(rec, f->payload, 32u);
    pack_result_metadata(f, rec + 32u);
}

LORA_IDLE_CODE void lora_result_pack_extended(const lora_result *f, uint8_t rec[LORA_EXTENDED_RECORD_BYTES])
{
    memset(rec, 0, LORA_EXTENDED_RECORD_BYTES);
    memcpy(rec, f->payload, f->len);
    pack_result_metadata(f, rec + 256u);
}

LORA_IDLE_CODE unsigned lora_demod_set(unsigned arg)
{
    unsigned preamble = (arg >> 8) & 0xFFu;
    if (preamble > 0 && preamble < 4u)
        return 1;
    dm.preamble = preamble ? preamble : 8;
    uint8_t sync_word = (uint8_t)(arg >> 16);
#if LORA_RUNTIME_SF
    configure_profile(RX_SF, sync_word ? sync_word : 0x34u);
#else
    lora_dsp_init(&RX_DSP, dm.preamble, sync_word ? sync_word : 0x34u);
#endif
    feed_init();
    dm.results_n = 0;
#ifdef GLORA_AIR14
    air14_clear();
#endif
    memset(dm.stat, 0, sizeof(dm.stat));
#if LORA_RX_SPLIT
    rx_frontend.skipped = rx_frontend.windows = rx_frontend.step_max = 0;
    rx_frontend.flip_late_max = rx_frontend.gain_step_max = 0;
#endif
    dm.windows = 0; /* the counters outside stat[] are the run's statistics too */
    dm.cycles = 0;
    dm.pump_max = 0;
    dm.step_max = 0;
    dm.ratio_max = 0.0f;
    dm.enabled = arg & 1u;
    dm.require_crc = (arg >> 1) & 1u;
    LORA_BARRIER();
    return 0;
}

void lora_demod_enable(int on)
{
    dm.enabled = on ? 1u : 0u;
    LORA_BARRIER();
}

LORA_IDLE_CODE void lora_demod_set_budget(uint32_t unit_cycles)
{
    dm.budget_unit = unit_cycles;
}

#if LORA_RX_PRECISION
uint32_t lora_demod_cs8_overrange(void) { return dm.cs8_overrange; }
uint32_t lora_demod_history_clipped(void) { return dm.history_clipped; }
unsigned lora_demod_history_scale_percent(void) { return dm.compact_history ? 60u : 100u; }
#endif

/* everything a run depends on; configuration and stats survive */
static void demod_reset(void)
{
    dm.ring[0] = (int8_t *)LORA_DEM_RING_RAM;
#ifdef ESPDR_RX_HEAP
    dm.ring[1] = (int8_t *)phase1;
#elif defined(LORA_DEM_SPLIT_HISTORY)
    dm.ring[1] = (int8_t *)LORA_PHASE1_DRAM_BASE;
#else
    dm.ring[1] = (int8_t *)LORA_DEM_RING_RAM + LORA_DEM_RING_BYTES;
#endif
    dm.write_abs = 0;
#ifdef GLORA_AIR14
    air14_reset(RX_SF, bandwidth_hz);
#endif
    dm.scan_abs = 0;
#if RX_HISTORY_EXTRA
    dm.history_pos = 0;
#endif
    dm.feed_k = 0;
#if RX_OUTER_BAND
    dm.quadrature = dm.pair_energy = 0;
    dm.wide_windows = 0;
#endif
#if LORA_AGC
    dm.agc_k = 0;
    dm.dc_k = 0;
    lora_agc_begin();
#endif
    dm.dc_i = dm.dc_q = 0;
#if LORA_RX_PRECISION
    dm.min_i = dm.min_q = INT16_MAX;
    dm.max_i = dm.max_q = INT16_MIN;
    dm.compact_history = 0;
    dm.cs8_overrange = dm.history_clipped = 0;
#endif
    dm.next_seq = 0;
    dm.feed_slot = 0;
    dm.slot_pos = 0;
    for (unsigned i = 0; i < SLOTS; i++)
        dm.slot_seq[i] = SLOT_FREE;
    dm.chain = -1;
    for (unsigned i = 0; i < RX_CANDIDATES; i++)
        RX_CONTEXTS[i].pending = 0;
#if LORA_SPECTRAL_RX
    rx = &RX_CONTEXTS[0];
    spectral_work.probe_read = spectral_work.probe_count = 0;
    spectral_work.probe_lost = spectral_work.probe_peak = 0;
    spectral_work.spectra = spectral_work.spectrum_head = spectral_work.next_candidate = 0;
    spectral_work.history_start = 0;
    memset(spectral_work.next_probe, 0, sizeof(spectral_work.next_probe));
#endif
    dm.results_n = 0;
#ifdef GLORA_AIR14
    air14_clear();
#endif
    dm.ratio_max = 0;
#ifdef LORA_PUMP_PAYLOAD_CYCLES
    dm.poll_payload_max = 0;
#endif
#if LORA_DETECT_AC
    dm.ac_sr = dm.ac_si = dm.ac_se = 0;
    for (unsigned i = 0; i < AC_WIN; i++)
        dm.ac_pr[i] = dm.ac_pi[i] = dm.ac_pe[i] = dm.ac_ye[i] = 0;
    dm.ac_xr = dm.ac_xq = 0;
    dm.ac_bxr = dm.ac_bxq = 0;
    for (unsigned i = 0; i < AC_WIN; i++)
        dm.ac_pxr[i] = dm.ac_pxq[i] = dm.ac_yr[i] = dm.ac_yq[i] = 0;
    dm.ac_br = dm.ac_bi = dm.ac_be = 0;
    dm.ac_run = dm.ac_low = dm.ac_trig = 0;
    dm.ac_armed = 1;
    dm.ac_hot = 0;
#endif
    dm.allowance = dm.budget_unit ? LORA_UNIT_BUDGET_CYCLES : 0;
    LORA_BARRIER();
}

void lora_demod_begin(void)
{
#if LORA_RUNTIME_SF
    if (RX_N == 0)
        configure_profile(RX_SF, 0x34u);
#endif
#if LORA_RX_SPLIT
    dm.split = 0;
    rx_frontend.skipped = rx_frontend.windows = rx_frontend.step_max = 0;
    rx_frontend.flip_late_max = rx_frontend.gain_step_max = 0;
#endif
    demod_reset();
#ifdef ESPDR_STANDARD_PHY
    lora_resampler_reset(&resampler);
#if LORA_RX_PRECISION
    clock_trim = (struct lora_clock) { 0 };
#endif
#endif
}

#if LORA_RX_SPLIT
void lora_demod_begin_split(void)
{
    lora_demod_begin();
    dm.split = 1;
    dm.backend_stage = dm.backend_idle = 0;
    dm.input_gap = 0;
    memset(&rx_frontend, 0, sizeof(rx_frontend));
}

/* The RF core is the sole producer in split mode. Notify after publishing
 * data or end-of-input, so an idle backend can test one word. */
static inline __attribute__((always_inline)) void frontend_notify(void)
{
    uint32_t epoch = __atomic_load_n(&rx_frontend.work_epoch, __ATOMIC_RELAXED);
    __atomic_store_n(&rx_frontend.work_epoch, epoch + 1u, __ATOMIC_RELEASE);
}

/* Publish an immutable chip cursor after each FIR chunk. The in-flight limit
 * was published before those writes, so the reader can validate window copies. */
static void publish_chips(void)
{
    uint32_t version = __atomic_load_n(&rx_frontend.chip_version, __ATOMIC_RELAXED);
    __atomic_store_n(&rx_frontend.chip_version, version + 1u, __ATOMIC_RELAXED);
    LORA_BARRIER();
    __atomic_store_n(&rx_frontend.chip_end, dm.write_abs, __ATOMIC_RELAXED);
    __atomic_store_n(&rx_frontend.gap_at, dm.input_gap, __ATOMIC_RELAXED);
#if RX_HISTORY_EXTRA
    __atomic_store_n(&rx_frontend.chip_pos, dm.history_pos, __ATOMIC_RELAXED);
#endif
    __atomic_store_n(&rx_frontend.chip_version, version + 2u, __ATOMIC_RELEASE);
    __atomic_store_n(&rx_frontend.chip_limit, dm.write_abs, __ATOMIC_RELEASE);
}
#endif

static inline void publish_unit(uint32_t sequence, const uint8_t *samples, unsigned n, unsigned format,
                                unsigned checked, unsigned rails)
{
    if (!dm.enabled)
        return;
    /* The two capture lanes call this concurrently. A producer owns only its
     * parity slot and must never touch consumer state such as next_seq or a
     * pending decode. The single pump consumer detects overwritten slots and
     * accounts for gaps in feed_step(). */
    if (n > SLOT_SAMPLES)
        n = SLOT_SAMPLES;
    unsigned s = sequence & (SLOTS - 1u);
#if LORA_RX_SPLIT
    if (dm.split)
        __atomic_store_n(&rx_frontend.input_end, sequence + 1u, __ATOMIC_RELEASE);
#endif
#ifdef ESPDR_STANDARD_PHY
    /* Preserve ownership until the consumer has finished copying this slot. */
    if (dm.slot_seq[s] != SLOT_FREE)
        return;
#endif
#if LORA_RX_PRECISION
    dm.slot_frac[s] = format;
#else
    (void)format;
#endif
#if LORA_AGC
    dm.slot_adc_checked[s] = (uint16_t)checked;
    dm.slot_adc_rails[s] = (uint16_t)rails;
#else
    (void)checked;
    (void)rails;
#endif
    memcpy(RX_SLOTS[s], samples, (format ? 4u : 2u) * n);
    dm.slot_len[s] = n;
    LORA_BARRIER();
    dm.slot_seq[s] = sequence;
#if LORA_RX_SPLIT
    if (dm.split)
        frontend_notify();
#endif
}

void lora_demod_put(uint32_t sequence, const uint8_t *samples, unsigned n)
{
    publish_unit(sequence, samples, n, 0, 0, 0);
}

#if LORA_RX_PRECISION
void lora_demod_put_cs16(uint32_t sequence, const uint8_t *samples, unsigned n, unsigned frac_bits)
{
    if (frac_bits <= LORA_INPUT_FRAC_BITS)
        publish_unit(sequence, samples, n, 1u + frac_bits, 0, 0);
}
#endif

void lora_demod_put_adc(uint32_t sequence, const uint8_t *samples, unsigned n, unsigned format,
                       unsigned checked, unsigned rails)
{
#if LORA_RX_PRECISION
    if (format > 1u + LORA_INPUT_FRAC_BITS)
        return;
#else
    if (format)
        return;
#endif
    publish_unit(sequence, samples, n, format, checked, rails);
}

/* Core 1 has its own instruction bank. Keep its producer path local to that
 * bank and touch only the slot owned by this sequence parity. The consumer on
 * core 0 performs all gap accounting and state transitions. */
__attribute__((section(".core1_text"), noinline))
void lora_demod_put_core1(uint32_t sequence, const uint8_t *samples, unsigned n)
{
    if (!dm.enabled)
        return;
    if (n > SLOT_SAMPLES)
        n = SLOT_SAMPLES;
    unsigned s = sequence & (SLOTS - 1u);
#ifdef ESPDR_STANDARD_PHY
    /* Preserve ownership until the consumer has finished copying this slot. */
    if (dm.slot_seq[s] != SLOT_FREE)
        return;
#endif
#if LORA_RX_PRECISION
    dm.slot_frac[s] = 0;
#endif
#if LORA_AGC
    dm.slot_adc_checked[s] = 0;
    dm.slot_adc_rails[s] = 0;
#endif
    uint8_t *dst = RX_SLOTS[s];
    for (unsigned i = 0; i < 2u * n; i++)
        dst[i] = samples[i];
    dm.slot_len[s] = n;
    LORA_BARRIER();
    dm.slot_seq[s] = sequence;
}

/* ---- pre-detector -------------------------------------------------------- */

#if LORA_DETECT_AC
/* Autocorrelation of ring 0 at the symbol delay, N chips. Inside a train of
 * identical up-chirps the product x[m] * conj(x[m - N]) keeps one phase, so
 * its vector sum S over the last 128 chips grows with the train, while its
 * yardstick E, the sum of |x|^2 over the same chips, grows with any signal:
 * |S| / E is the coherent share of the window, near 1 in a clean preamble and
 * a small number with no bias in noise. (E is the energy, not the sum of the
 * products' magnitudes: the two differ only where the window edges cross a
 * change of level, and the energy is one multiply per chip.)
 *
 * The sums run per block of AC_BLK chips and fold into the window when a
 * block closes, so a chip costs six multiplies and an evaluation comes every
 * AC_BLK chips: |S|^2 against th^2 * E * E', squares against squares, in float
 * only for the conversions. The test on the C code (test_demod ac) chose the
 * thresholds.
 *
 * E' is the energy of the window a symbol back, the one whose chips are
 * conjugated into S. By Cauchy-Schwarz |S|^2 <= E * E', so the metric cannot
 * pass 1 - against E^2 alone it could: right after a frame the delayed window
 * still held the frame's last symbol while the current one was flat, a few
 * +-1 chips times +-25 gave a metric of 1..21 and a trigger (measured on the
 * air capture).
 *
 * A DC offset adds |d|^2 to every product in phase and sends |S| / E towards
 * 1, so the mean of the window's chips d is taken out first, in the sums:
 * S - d * conj(X1), X1 the sum of the chips a symbol back (the window as it
 * stood AC_WIN blocks ago), and E - |d|^2 * 128. That costs two adds per chip
 * and three squares per evaluation, and no more of the stream than the sums
 * already hold.
 *
 * LORA_AC_RUN evaluations in a row above the threshold open a trigger: from there
 * on the detector's FFT windows run (they give the timing, which this cannot)
 * until a chain of them confirms the preamble, AC_MAX_WINDOWS pass, or a
 * window comes up quiet while the metric is cold. The trigger disarms the
 * pre-detector; a level below the re-arm threshold for AC_LOW evaluations
 * arms it again, and so does such a quiet window. */
static void ac_chip(unsigned c, int ir, int iq)
{
    const int8_t *y = dm.ring[0] + 2u * ((c + LORA_DEM_RING_CHIPS - RX_N) % LORA_DEM_RING_CHIPS);
    int jr = y[0], jq = y[1];
    dm.ac_br += ir * jr + iq * jq; /* x[m] * conj(x[m - N]) */
    dm.ac_bi += iq * jr - ir * jq;
    dm.ac_be += ir * ir + iq * iq;
    dm.ac_bxr += ir;
    dm.ac_bxq += iq;
    c++;
    if (c % AC_BLK != 0u)
        return;
    unsigned b = (c / AC_BLK) % AC_WIN;
    int32_t dr = dm.ac_yr[b], dq = dm.ac_yq[b]; /* read before the block reuses the slot */
    int32_t de = dm.ac_ye[b];
    dm.ac_sr += dm.ac_br - dm.ac_pr[b];
    dm.ac_si += dm.ac_bi - dm.ac_pi[b];
    dm.ac_se += dm.ac_be - dm.ac_pe[b];
    dm.ac_pr[b] = dm.ac_br;
    dm.ac_pi[b] = dm.ac_bi;
    dm.ac_pe[b] = dm.ac_be;
    dm.ac_br = dm.ac_bi = dm.ac_be = 0;
    dm.ac_xr += dm.ac_bxr - dm.ac_pxr[b];
    dm.ac_xq += dm.ac_bxq - dm.ac_pxq[b];
    dm.ac_pxr[b] = dm.ac_bxr;
    dm.ac_pxq[b] = dm.ac_bxq;
    dm.ac_bxr = dm.ac_bxq = 0;
    dm.ac_yr[b] = dm.ac_xr;
    dm.ac_yq[b] = dm.ac_xq;
    dm.ac_ye[b] = dm.ac_se;
    if (c < AC_BLK * AC_WIN + RX_N)
        return; /* not yet a window of whole blocks behind the delayed chip */

#if LORA_SF == 8
    /* A full-scale 256-chip complex sum squared can reach 2^31. */
    int64_t xr = dm.ac_xr, xq = dm.ac_xq;
    int64_t yr = dr, yq = dq;
#else
    int32_t xr = dm.ac_xr, xq = dm.ac_xq;
    int32_t yr = dr, yq = dq;
#endif
    int32_t sr = dm.ac_sr - ((xr * yr + xq * yq) >> RX_SF);
    int32_t si = dm.ac_si - ((xq * yr - xr * yq) >> RX_SF);
    int32_t se = dm.ac_se - ((xr * xr + xq * xq) >> RX_SF);
    int32_t ye = de - ((yr * yr + yq * yq) >> RX_SF); /* delayed window, mean removed */
    float s2 = (float)sr * (float)sr + (float)si * (float)si;
    float e2 = (float)se * (float)ye;
    if (se <= 0 || ye <= 0) { /* every chip of a window equal: nothing coherent in it */
        s2 = 0.0f;
        e2 = 1.0f;
    }
    dm.ac_hot = s2 > (float)LORA_AC_TH2_Q8 * (1.0f / 256.0f) * e2;
    if (dm.ac_hot) {
        dm.ac_low = 0;
        if (++dm.ac_run >= LORA_AC_RUN && dm.ac_armed && !dm.ac_trig && !rx->pending) {
            dm.ac_armed = 0;
            dm.ac_trig = 1;
            dm.ac_trig_windows = 0;
            dm.scan_abs = c & ~(STRIDE - 1u); /* a window on the 32-chip grid from here on */
            dm.chain = -1;
            dm.stat[LORA_STAT_AC_TRIG]++;
            TRACE("lora: pre-detector fired after chip %u (metric %.3f, energies %d %d)\n", c,
                  s2 / (e2 + 1e-30f), se, ye);
        }
        return;
    }
    dm.ac_run = 0;
    if (s2 < (float)AC_REARM2_Q8 * (1.0f / 256.0f) * e2) {
        if (++dm.ac_low >= AC_LOW)
            dm.ac_armed = 1;
    } else {
        dm.ac_low = 0;
    }
}
#endif

/* ---- feed: 250 ksps cs8 -> chip-rate rings ------------------------------ */

/* The FIR has an odd number of taps, so it delays the stream by half its
 * length: out0[m] = sum_j w[j] * x[2m+2*D-j] (D = FIR_DELAY) is complete
 * when sample 2m+2D arrives, out1[m] = sum_j w[j] * x[2m+2D+1-j] with sample
 * 2m+2D+1. The latter is the later half of chip m: once it is stored, both
 * rings hold m chips. */
#define FIR_DELAY ((LORA_DEC_TAPS - 1u) / 2u)

/* The paired phases share the write index. The optional tail is a
 * continuation of each phase, stored in the reserved spectral bank. */
static inline void write_chip(unsigned phase, int8_t re, int8_t im)
{
    int8_t *r = dm.ring[phase];
#if RX_HISTORY_EXTRA
    unsigned pos = dm.history_pos;
    if (pos >= LORA_DEM_RING_CHIPS) {
        r = RX_HISTORY_TAIL[phase];
        pos -= LORA_DEM_RING_CHIPS;
    }
#else
    unsigned pos = dm.write_abs % LORA_DEM_RING_CHIPS;
#endif
    r[2u * pos] = re;
    r[2u * pos + 1u] = im;
#if LORA_DETECT_AC
    if (!phase)
        ac_chip(dm.write_abs, re, im);
#endif
    if (phase) {
        dm.write_abs++;
#if RX_HISTORY_EXTRA
        if (++dm.history_pos == RX_HISTORY_CHIPS)
            dm.history_pos = 0;
#endif
    }
}

#if LORA_FEED_FIXED
/* The fixed-point taps: the float ones times the ring scale, Q15. The sum of
 * their magnitudes stays below 0.6 * 1.4 * 32768 = 27500, so with Q6 samples
 * (up to 16384) the accumulator stays below 4.5e8, well inside int32. */
#if LORA_FEED_PIE && LORA_DEC_TAPS != 17
#undef LORA_FEED_PIE /* the vector layout below is for seventeen taps */
#define LORA_FEED_PIE 0
#endif

#if LORA_FEED_PIE
/* Taps for the vector unit: five vectors of four packed samples, in time
 * order x[k-16] .. x[k] and the three words past them; per vector, I: the
 * sample's tap in its I half and zero in its Q half, Q: the other way round. */
static int32_t feed_vtaps[2][20] __attribute__((aligned(16)));
#endif

static void feed_init(void)
{
    for (unsigned j = 0; j < LORA_DEC_TAPS; j++) {
        const float gain = LORA_RX_PRECISION ? 1.0f : LORA_RING_SCALE;
        uint32_t t = (uint16_t)(int16_t)lora_lrintf(RX_DSP.win[j] * gain * 32768.0f);
        dm.ftap[j] = (int32_t)(t | (t << 16)); /* both halves alike, as unsigned: a negative tap shifts in the unsigned */

    }
#if LORA_FEED_PIE
    for (unsigned v = 0; v < 5u; v++)
        for (unsigned m = 0; m < 4u; m++) {
            /* vector v, word m is sample x[k - j] */
            int j = 16 - (int)(4u * v + m);
            int32_t c = j >= 0 ? (int32_t)(int16_t)dm.ftap[j] : 0;
            feed_vtaps[0][4u * v + m] = (int32_t)(uint32_t)(uint16_t)c;
            feed_vtaps[1][4u * v + m] = (int32_t)((uint32_t)(uint16_t)c << 16);
        }
#endif
}

/* One FIR output from the history: hp[0] is sample k, hp[-j] sample k - j.
 * The scalar loop is the reference; with the vector unit in use it is
 * compiled for lora_demod_bench() alone, between captures. */
#if LORA_FEED_PIE
#define FIR_SCALAR_CODE LORA_IDLE_CODE
#else
#define FIR_SCALAR_CODE static inline __attribute__((always_inline))
#endif
FIR_SCALAR_CODE void feed_fir_scalar(const int32_t *hp, int32_t *pai, int32_t *paq)
{
    int32_t ai = 0, aq = 0;
#pragma GCC unroll 32
    for (unsigned j = 0; j < LORA_DEC_TAPS; j++) {
        int32_t d = hp[-(int)j], c = dm.ftap[j];
        ai += (int32_t)(int16_t)d * (int32_t)(int16_t)c;
        aq += (int32_t)(int16_t)(d >> 16) * (int32_t)(int16_t)(c >> 16);
    }
    *pai = ai;
    *paq = aq;
}

#if LORA_FEED_PIE
/* The same sum on the ESP32-S3's vector unit. Six aligned vectors from the
 * 16-byte boundary below x[k-16] cover the twenty words from there; ee.src.q
 * shifts each pair down by the boundary offset (SAR, set by ee.ld.128.usar)
 * into the five vectors of the run, the last ending in x[k] and the three
 * words of padding past it, which the zero taps drop. Each ee.vmulas.s16.accx
 * multiplies eight signed halfwords pairwise and adds the products to the
 * 40-bit ACCX: five per component. The sums are integers, so the order of the
 * products does not matter and the result is the scalar loop's. */
static inline __attribute__((always_inline)) void feed_fir_pie(const int32_t *hp, int32_t *pai, int32_t *paq)
{
    const int32_t *w = hp - 16;
    const int32_t *ti = feed_vtaps[0], *tq = feed_vtaps[1];
    int32_t ri, rq;
    __asm__ volatile(
        "ee.ld.128.usar.ip q0, %[w], 16\n"
        "ee.vld.128.ip q1, %[w], 16\n ee.vld.128.ip q2, %[w], 16\n ee.vld.128.ip q3, %[w], 16\n"
        "ee.vld.128.ip q4, %[w], 16\n ee.vld.128.ip q5, %[w], 0\n"
        "ee.src.q q0, q0, q1\n ee.src.q q1, q1, q2\n ee.src.q q2, q2, q3\n ee.src.q q3, q3, q4\n"
        "ee.src.q q4, q4, q5\n"
        "ee.zero.accx\n"
        "ee.vld.128.ip q5, %[ti], 16\n ee.vmulas.s16.accx q0, q5\n"
        "ee.vld.128.ip q5, %[ti], 16\n ee.vmulas.s16.accx q1, q5\n"
        "ee.vld.128.ip q5, %[ti], 16\n ee.vmulas.s16.accx q2, q5\n"
        "ee.vld.128.ip q5, %[ti], 16\n ee.vmulas.s16.accx q3, q5\n"
        "ee.vld.128.ip q5, %[ti], 0\n ee.vmulas.s16.accx q4, q5\n"
        "rur.accx_0 %[ri]\n"
        "ee.zero.accx\n"
        "ee.vld.128.ip q5, %[tq], 16\n ee.vmulas.s16.accx q0, q5\n"
        "ee.vld.128.ip q5, %[tq], 16\n ee.vmulas.s16.accx q1, q5\n"
        "ee.vld.128.ip q5, %[tq], 16\n ee.vmulas.s16.accx q2, q5\n"
        "ee.vld.128.ip q5, %[tq], 16\n ee.vmulas.s16.accx q3, q5\n"
        "ee.vld.128.ip q5, %[tq], 0\n ee.vmulas.s16.accx q4, q5\n"
        "rur.accx_0 %[rq]\n"
        : [w] "+a"(w), [ti] "+a"(ti), [tq] "+a"(tq), [ri] "=a"(ri), [rq] "=a"(rq)
        :
        : "memory");
    *pai = ri;
    *paq = rq;
}
#endif

#if LORA_AGC
/* A frame the demodulator is on: detected, or being decoded. The gain steps while there is
   none, unless the input clips. */
static int frame_busy(void)
{
    if (rx->pending || dm.chain >= 0)
        return 1;
    for (unsigned i = 0; i < RX_CANDIDATES; i++)
        if (RX_CONTEXTS[i].pending)
            return 1;
#if LORA_DETECT_AC
    return dm.ac_trig != 0;
#else
    return 0;
#endif
}
#endif

static void feed_sample(int xr, int xi)
{
    unsigned k = dm.feed_k;
#if LORA_STREAM_CONJ
    xi = -xi; /* LO - RF in, RF - LO from here on */
#endif
#if LORA_AGC
    /* The gain law takes one sample in eight and a block of 1024. When it steps the gain the
       DC offset goes with it: the estimate starts over on this sample, by its own count, so
       the filter's history keeps its place. */
    int agc_take = 0;
    if (lora_agc_state.enabled || lora_agc_state.hold_steps || lora_agc_state.pending) {
        agc_take = (dm.agc_k & 7u) == 0u;
        dm.agc_k++;
        if ((dm.agc_k & 1023u) == 0u) {
#if LORA_RX_SPLIT
            if (dm.split) {
                if (!rx_frontend.gain_pending) {
                    lora_agc_plan(frame_busy());
                    if (lora_agc_state.planned) {
                        unsigned request = lora_agc_state.planned | (lora_agc_state.planned_urgent << 8);
                        rx_frontend.gain_pending = 1;
                        __atomic_store_n(&rx_frontend.gain_request, request, __ATOMIC_RELEASE);
                        lora_agc_state.planned = 0;
                    }
                }
            } else
#endif
            if (lora_agc_block(frame_busy()))
                dm.dc_k = 0;
        }
    }
    unsigned dc_k = dm.dc_k; /* the sample's place in the DC estimate */
    /* The first post-DC sample selects the history scale. Advance once
     * more so the steady path never recomputes it from frozen extrema. */
    if (dc_k <= 1024u)
        dm.dc_k = dc_k + 1u;
#else
#define dc_k k
#endif
#if LORA_RX_PRECISION
    int32_t a = xr, b = xi;
    if (dc_k == 0u) { /* the start of a run, or a step of the receive gain */
        dm.dc_i = dm.dc_q = 0;
#if LORA_RX_FOLLOW_DC
        dm.residual_i = dm.residual_q = 0;
        dm.follow_dc = dm.dc_activity = dm.dc_ready = dm.dc_samples = 0;
#endif
        dm.min_i = dm.min_q = INT16_MAX;
        dm.max_i = dm.max_q = INT16_MIN;
        dm.compact_history = 0;
    }
    if (dc_k < 1024u) {
        if (a < dm.min_i) dm.min_i = a;
        if (a > dm.max_i) dm.max_i = a;
        if (b < dm.min_q) dm.min_q = b;
        if (b > dm.max_q) dm.max_q = b;
#if !LORA_DC_NONE
        dm.dc_i += a;
        dm.dc_q += b;
#if LORA_AGC && LORA_RX_FOLLOW_DC
        /* After a gain step, 1024 raw pairs span a whole SF6 preamble.
         * Use one symbol for a provisional offset while the full mean
         * keeps accumulating unmodified samples. The residual tracker
         * only starts after this block, so borrow its two accumulators. */
        if (k != dc_k) {
            if (dc_k == 127u) {
                /* Ignore small sample means, using the same 1.75 LSB
                 * threshold as the residual tracker below. */
                const int gate = 224 * (int)INPUT_SCALE;
                if (dm.dc_i > gate || dm.dc_i < -gate ||
                    dm.dc_q > gate || dm.dc_q < -gate) {
                    dm.residual_i = (dm.dc_i + 64) >> 7;
                    dm.residual_q = (dm.dc_q + 64) >> 7;
                }
            } else if (dc_k >= 128u) {
                a -= dm.residual_i;
                b -= dm.residual_q;
                if (dc_k == 1023u)
                    dm.residual_i = dm.residual_q = 0;
            }
        }
#endif
        if (dc_k == 1023u) {
            dm.dc_i = (dm.dc_i + 512) >> 10;
            dm.dc_q = (dm.dc_q + 512) >> 10;
        }
#endif
    } else {
        /* Choose once, at the same boundary as DC removal. A varying
         * sample scale inside symbols would spread their FFT peaks. */
        if (dc_k == 1024u)
            dm.compact_history = dm.max_i - dm.min_i > 180 * (int)INPUT_SCALE ||
                                 dm.max_q - dm.min_q > 180 * (int)INPUT_SCALE;
#if !LORA_DC_NONE
        a -= dm.dc_i;
        b -= dm.dc_q;
#endif
    }
#else
    int32_t a = xr * 64, b = xi * 64;
    if (dc_k == 0u) /* the start of a run, or a step of the receive gain */
        dm.dc_i = dm.dc_q = 0;
#if !LORA_DC_NONE
    /* DC: the mean of the first 1024 samples, frozen after that. Nothing is
     * subtracted while the mean forms - a moving estimate would amplitude-
     * modulate the stream and smear the symbol tones. The offset itself is
     * harmless: it dechirps into bin 0, away from the symbols. */
    if (dc_k >= 1024u) {
        a -= dm.dc_i >> 2; /* the mean, 1/256 LSB, is Q6 */
        b -= dm.dc_q >> 2;
    } else {
        dm.dc_i += xr; /* the sum, until the mean is complete */
        dm.dc_q += xi;
        if (dc_k == 1023u) {
            dm.dc_i = (dm.dc_i + 2) >> 2;
            dm.dc_q = (dm.dc_q + 2) >> 2;
        }
    }
#endif
#endif
    unsigned p = k & 31u;
#if LORA_AGC
    /* measured with the DC taken out, once the estimate stands (not in the 1024 samples a
       step of the gain costs: they are the estimate's own) */
    if (agc_take && dc_k >= 1024u)
        lora_agc_sample(a, b);
#endif
#if LORA_RX_FOLLOW_DC
    /* Measure adjacent differences until a quiet 1024-pair interval.
     * Differences cancel the DC itself. Clip each vote at 8 LSB so one
     * pulse cannot spoil a whole interval. Keep trying if gain settling
     * or an interferer occupied the beginning of the capture. */
    if (dm.require_crc && !dm.dc_ready) {
        if (dc_k) {
            uint32_t last = (uint32_t)dm.hist[(k - 1u) & 31u];
            int di = a - (int16_t)last;
            int dq = b - (int16_t)(last >> 16);
            if (di < 0) di = -di;
            if (dq < 0) dq = -dq;
            const int cap = 8 * (int)INPUT_SCALE;
            dm.dc_activity += (di < cap ? di : cap) + (dq < cap ? dq : cap);
        }
        if (++dm.dc_samples == 1024u) {
            dm.dc_samples = 0;
            dm.dc_ready = dm.dc_activity < 7u * 1024u * INPUT_SCALE;
            dm.dc_activity = 0;
        }
    }
    /* AGC observes unmodified levels. Limit the influence of bursts on
     * the residual IIR, not on the samples entering the FIR. */
    if (dc_k >= 1024u && dm.dc_ready) {
        const int cap = 6 * (int)INPUT_SCALE;
        int di = a - ((dm.residual_i + 32) >> 6);
        int dq = b - ((dm.residual_q + 32) >> 6);
        dm.residual_i += di < -cap ? -cap : di > cap ? cap : di;
        dm.residual_q += dq < -cap ? -cap : dq > cap ? cap : dq;
        if (!dm.follow_dc && !(k & 31u)) {
            const int gate = 112 * (int)INPUT_SCALE; /* 1.75 LSB in Q6 */
            if (dm.residual_i > gate || dm.residual_i < -gate ||
                dm.residual_q > gate || dm.residual_q < -gate)
                dm.follow_dc = 1;
        }
        if (dm.follow_dc) {
            a = di;
            b = dq;
        }
    }
#endif
    dm.hist[p] = dm.hist[p + 32u] = (int32_t)((uint32_t)(uint16_t)a | ((uint32_t)(uint16_t)b << 16));
#if RX_OUTER_BAND
    /* The quadrature component of lag-one correlation is small for
     * symmetric noise. Estimate its absolute magnitude over a fixed block
     * before detection, independent of chirp boundaries and decoder state.
     * Only the estimator subsamples. Both FIR paths consume all input.
     * The normalized lag magnitude must exceed 0.4 (pair_energy
     * contains both samples). Hold across three block boundaries. */
    if (bandwidth_hz == NBLORA_BW_DEFAULT && (k & 3u) == 3u) {
        uint32_t prev = (uint32_t)dm.hist[p - 1u];
        int x = (int16_t)prev >> 3, y = (int16_t)(prev >> 16) >> 3;
        int u = a >> 3, v = b >> 3;
        dm.quadrature += x * v - y * u;
        dm.pair_energy += x * x + y * y + u * u + v * v;
        if ((k & (2u * RX_N - 1u)) == 2u * RX_N - 1u) {
            int q = dm.quadrature;
            if ((q < 0 ? -q : q) > dm.pair_energy / 5)
                dm.wide_windows = 3;
            else if (dm.wide_windows)
                --dm.wide_windows;
            dm.quadrature = dm.pair_energy = 0;
        }
    }
#endif
    dm.feed_k++;
    LORA_COST_SAMPLE();

    unsigned phase = k & 1u;
    if (k < 2u * FIR_DELAY + phase)
        return;
    const int32_t *hp = dm.hist + p + 32u; /* hp[0] is sample k, hp[-j] sample k - j */
    int32_t ai, aq;
#if LORA_FEED_PIE
    feed_fir_pie(hp, &ai, &aq);
#else
    feed_fir_scalar(hp, &ai, &aq);
#endif
#if LORA_RX_PRECISION
#if RX_OUTER_BAND
    /* Mix the low-pass output with its group-delay matched input.
     * Both responses are symmetric about DC. Keep the same clock, LO,
     * sample count, passband gain at DC and Q15 accumulator scale. */
    if (dm.wide_windows) {
        uint32_t center = (uint32_t)hp[-(int)FIR_DELAY];
        ai = (ai >> 1) + (int16_t)center * 16384;
        aq = (aq >> 1) + (int16_t)(center >> 16) * 16384;
    }
#endif
    if (dm.compact_history) {
        /* 77/128 is about 0.60. Shift first to fit the 32-bit product. */
        ai = (ai >> 7) * 77;
        aq = (aq >> 7) * 77;
    }
#endif
    const unsigned bits = 15u + FEED_FRAC_BITS;
    ai = (ai + (1 << (bits - 1u))) >> bits;
    aq = (aq + (1 << (bits - 1u))) >> bits;
#if LORA_RX_PRECISION
    dm.history_clipped += (unsigned)(ai > 126 || ai < -126 || aq > 126 || aq < -126);
#endif
    if (ai > 126)
        ai = 126;
    else if (ai < -126)
        ai = -126;
    if (aq > 126)
        aq = 126;
    else if (aq < -126)
        aq = -126;
    write_chip(phase, (int8_t)ai, (int8_t)aq);
}
#else
static void feed_init(void)
{
}

static void feed_sample(float xr, float xi)
{
    unsigned k = dm.feed_k;
#if LORA_STREAM_CONJ
    xi = -xi; /* LO - RF in, RF - LO from here on */
#endif
    unsigned e = (k & 31u) * 2u;
#if !LORA_DC_NONE
    /* DC: the mean of the first 1024 samples, frozen after that. Nothing is
     * subtracted while the mean forms - a moving estimate would amplitude-
     * modulate the stream and smear the symbol tones. The offset itself is
     * harmless: it dechirps into bin 0, away from the symbols. */
    if (k >= 1024u) {
        xr -= dm.dc_i;
        xi -= dm.dc_q;
    } else {
        dm.dc_i += xr / 1024.0f;
        dm.dc_q += xi / 1024.0f;
    }
#endif
    dm.hist[e] = xr;
    dm.hist[e + 1u] = xi;
    dm.feed_k++;
    LORA_COST_SAMPLE();

    unsigned phase = k & 1u;
    if (k < 2u * FIR_DELAY + phase)
        return;
    float ar = 0, ai = 0;
    for (unsigned j = 0; j < LORA_DEC_TAPS; j++) {
        unsigned e2 = ((k + 32u - j) & 31u) * 2u;
        float w = RX_DSP.win[j];
        ar += w * dm.hist[e2];
        ai += w * dm.hist[e2 + 1u];
    }
    /* int8 ring: the FIR's sum of |taps| is 1.39, so full-scale samples would
     * not fit a byte at unity gain; the scale leaves headroom, and the clamp
     * saturates what exceeds it anyway */
    ar *= LORA_RING_SCALE;
    ai *= LORA_RING_SCALE;
    if (ar > 126.0f)
        ar = 126.0f;
    else if (ar < -126.0f)
        ar = -126.0f;
    if (ai > 126.0f)
        ai = 126.0f;
    else if (ai < -126.0f)
        ai = -126.0f;
    write_chip(phase, (int8_t)(int)lora_lrintf(ar), (int8_t)(int)lora_lrintf(ai));
}
#endif

#if defined(ESPDR_STANDARD_PHY) && LORA_RX_PRECISION
static void feed_clock_sample(int16_t i, int16_t q)
{
    struct lora_clock *clock = &clock_trim;
    for (unsigned k = 0; k < 3u; k++) {
        clock->i[k] = clock->i[k + 1u];
        clock->q[k] = clock->q[k + 1u];
    }
    clock->i[3] = i;
    clock->q[3] = q;
    if (clock->count < 4u && ++clock->count < 4u)
        return;
    while (clock->phase < LORA_CLOCK_ONE) {
        int32_t fraction = (int32_t)(clock->phase >> 12);
        feed_sample(lora_input_limit(lora_clock_interpolate(clock->i, fraction)),
                    lora_input_limit(lora_clock_interpolate(clock->q, fraction)));
        clock->phase += clock_step;
    }
    clock->phase -= LORA_CLOCK_ONE;
}
#endif

static void feed(const uint8_t *samples, unsigned n)
{
    for (unsigned i = 0; i < n; i++) {
#if LORA_RX_PRECISION
        int re = (int)(int8_t)samples[2 * i] * (int)INPUT_SCALE;
        int im = (int)(int8_t)samples[2 * i + 1] * (int)INPUT_SCALE;
#ifdef ESPDR_STANDARD_PHY
        if (clock_tenths_ppm && bandwidth_hz != NBLORA_BW_WIDE)
            feed_clock_sample((int16_t)re, (int16_t)im);
        else
#endif
            feed_sample(re, im);
#else
        feed_sample((int8_t)samples[2 * i], (int8_t)samples[2 * i + 1]);
#endif
    }
}

#if LORA_RX_PRECISION
static void feed_cs16(const uint8_t *samples, unsigned n, unsigned frac_bits)
{
    const unsigned wide = bandwidth_hz == NBLORA_BW_WIDE;
    int16_t iq[2u * (FEED_STEP + LORA_WIDE_EXTRA)];
    int16_t *source = iq + (wide ? 2u * LORA_WIDE_EXTRA : 0u);
    int gain = 1 << (LORA_INPUT_FRAC_BITS - frac_bits);
    unsigned over = 0;
    for (unsigned i = 0; i < n; i++) {
        const uint8_t *p = samples + 4u * i;
        int32_t re = (int16_t)(p[0] | (p[1] << 8)) * gain;
        int32_t im = (int16_t)(p[2] | (p[3] << 8)) * gain;
        /* Count samples that would have exceeded CS8 after rounding. */
        over += (unsigned)((uint32_t)(re + 1028) >= 2048u ||
                           (uint32_t)(im + 1028) >= 2048u);
        source[2u * i] = lora_input_limit(re);
        source[2u * i + 1u] = lora_input_limit(im);
    }
    dm.cs8_overrange += over;
    if (wide && clock_tenths_ppm)
        n = lora_resample_wide_clock(&resampler, (const uint8_t *)source, n, (uint8_t *)iq, 1, clock_step_wide);
    else if (bandwidth_hz != NBLORA_BW_DEFAULT)
        n = lora_resample_precise(&resampler, source, n, iq, wide);
    if (clock_tenths_ppm && bandwidth_hz != NBLORA_BW_WIDE) {
        for (unsigned i = 0; i < n; i++)
            feed_clock_sample(iq[2u * i], iq[2u * i + 1u]);
    } else {
        for (unsigned i = 0; i < n; i++)
            feed_sample(iq[2u * i], iq[2u * i + 1u]);
    }
}
#endif

/* ---- detector ----------------------------------------------------------- */

static void pending_start(void);
#if LORA_SPECTRAL_RX
static int same_sync(const struct rx_candidate *a, const struct rx_candidate *b);
#endif

#if LORA_SPECTRAL_RX
static unsigned preamble_hint(uint32_t start)
{
    return RX_BIN(start + rx->acquisition_bin);
}

#if SPECTRAL_PHASE
/* The phase advance between disjoint upchirps is the fractional CFO.
 * Normalize each product so a loud window cannot dominate the estimate.
 * Treat high-energy windows as possible bursts and use this only as a retry. */
static float spectral_cfo(unsigned bin)
{
    float floor = spectral_work.energy[0];
    for (unsigned j = 1; j < SPECTRAL_DEPTH; j++)
        if (spectral_work.energy[j] < floor)
            floor = spectral_work.energy[j];

    float re = 0.0f, im = 0.0f;
    unsigned pairs = 0;
    for (unsigned j = 1; j < SPECTRAL_DEPTH; j++) {
        unsigned a = (spectral_work.spectrum_head + j - 1u) % SPECTRAL_DEPTH;
        unsigned b = (a + 1u) % SPECTRAL_DEPTH;
        if (spectral_work.energy[a] > 4.0f * floor || spectral_work.energy[b] > 4.0f * floor ||
            spectral_work.spectrum[a][bin] < SPECTRAL_MIN_PEAK || spectral_work.spectrum[b][bin] < SPECTRAL_MIN_PEAK)
            continue;
        const int16_t *x = spectral_work.bins[a] + 2u * bin;
        const int16_t *y = spectral_work.bins[b] + 2u * bin;
        float cr = (float)y[0] * x[0] + (float)y[1] * x[1];
        float ci = (float)y[1] * x[0] - (float)y[0] * x[1];
        float inv = 1.0f / sqrtf(cr * cr + ci * ci);
        re += cr * inv;
        im += ci * inv;
        pairs++;
    }
    if (pairs < 2u || re * re + im * im < 0.72f * (float)(pairs * pairs))
        return NAN;
    return atan2f(im, re) / (2.0f * (float)M_PI);
}
#endif

static void enqueue_probe(uint32_t start, unsigned bin, unsigned score)
{
    if (spectral_work.probe_count == RX_PROBES) {
        spectral_work.probe_lost++;
        return;
    }
    unsigned tail = (spectral_work.probe_read + spectral_work.probe_count) % RX_PROBES;
    struct rx_probe *probe = &rx_pipeline.probes[tail];
    probe->window = start;
    probe->bin = (uint16_t)bin;
    probe->score = (uint16_t)(score / SPECTRAL_DEPTH);
#if SPECTRAL_PHASE
    probe->cfo = spectral_cfo(bin);
#endif
    if (++spectral_work.probe_count > spectral_work.probe_peak)
        spectral_work.probe_peak = spectral_work.probe_count;
}

static int tracking_probe(uint32_t start, unsigned bin)
{
    for (unsigned i = 0; i < RX_CANDIDATES; i++) {
        const struct rx_candidate *other = &RX_CONTEXTS[i];
        unsigned diff = RX_BIN(bin - start - other->acquisition_bin + 2u);
        if (other->pending && other->stage == P_FIND_SYNC && diff <= 4u)
            return 1;
    }
    return 0;
}

static RX_APP_CODE void search_spectrum(uint32_t start)
{
    float total = 0.0f;
    for (unsigned k = 0; k < RX_N; k++)
        total += mag[k];
#if SPECTRAL_PHASE
    spectral_work.energy[spectral_work.spectrum_head] = total;
#endif
    float scale = (float)(RX_N * SPECTRAL_POWER_ONE) / (total + 1e-12f);
    uint16_t *current = spectral_work.spectrum[spectral_work.spectrum_head];
    for (unsigned k = 0; k < RX_N; k++)
        current[k] = (uint16_t)(mag[k] * scale);
    spectral_work.spectrum_head = (spectral_work.spectrum_head + 1u) % SPECTRAL_DEPTH;
    if (spectral_work.spectra < SPECTRAL_DEPTH && ++spectral_work.spectra < SPECTRAL_DEPTH)
        return;

    /* Qualify every persistent line on this grid, even with all decoders occupied.
     * mag is scratch now. Keep the strongest score within each five-bin neighborhood. */
    _Static_assert(SPECTRAL_DEPTH == 4u, "persistence test uses three out of four spectra");
    unsigned first = RX_N, end = 0u;
    for (unsigned k = 0; k < RX_N; k++) {
        mag[k] = 0.0f;
        if (spectral_work.next_probe[k] && (int32_t)(start + RX_N - spectral_work.next_probe[k]) < 0)
            continue;
        spectral_work.next_probe[k] = 0;
        /* Stop reading rows once three supporting spectra are impossible. */
        unsigned a = spectral_work.spectrum[0][k];
        unsigned b = spectral_work.spectrum[1][k];
        if (a < SPECTRAL_MIN_PEAK && b < SPECTRAL_MIN_PEAK)
            continue;
        unsigned c = spectral_work.spectrum[2][k];
        unsigned supporting = (a >= SPECTRAL_MIN_PEAK) + (b >= SPECTRAL_MIN_PEAK) + (c >= SPECTRAL_MIN_PEAK);
        if (supporting < 2u)
            continue;
        unsigned d = spectral_work.spectrum[3][k];
        unsigned sum = a + b + c + d;
        if (supporting + (d >= SPECTRAL_MIN_PEAK) >= 3u && sum > 20u * SPECTRAL_POWER_ONE &&
            !tracking_probe(start, k)) {
            mag[k] = (float)sum;
            if (first == RX_N)
                first = k;
            end = k + 1u;
        }
    }
    for (unsigned k = first; k < end; k++) {
        if (mag[k] == 0.0f)
            continue;
        int strongest = 1;
        for (unsigned i = RX_N - 2u; i <= RX_N + 2u; i++) {
            unsigned neighbor = RX_BIN(k + i);
            if (mag[neighbor] > mag[k] || (mag[neighbor] == mag[k] && neighbor < k)) {
                strongest = 0;
                break;
            }
        }
        if (!strongest)
            continue;
        enqueue_probe(start, k, (unsigned)mag[k]);
        for (unsigned i = RX_N - 2u; i <= RX_N + 2u; i++)
            spectral_work.next_probe[RX_BIN(k + i)] = start + (1u + SPECTRAL_DEPTH) * RX_N;
    }
}

static int spectral_step(void)
{
    uint32_t start = dm.scan_abs;
    if (dm.write_abs - start < RX_N)
        return 0;
    dm.scan_abs += RX_N;
    if (!ring_holds(start)) {
        spectral_work.spectra = 0;
        dm.stat[LORA_STAT_SCAN_SKIP]++;
        return 1;
    }
#if SPECTRAL_PHASE
    window_eval(dm.ring[0], start, RX_DOWN, 0, NULL, RX_N,
                spectral_work.bins[spectral_work.spectrum_head]);
#else
    window(dm.ring[0], start, RX_DOWN, 0);
#endif
    search_spectrum(start);
    return 1;
}

static RX_APP_CODE int admit_probe(void)
{
    if (!spectral_work.probe_count)
        return 0;
    const struct rx_probe *probe = &rx_pipeline.probes[spectral_work.probe_read];
    if (!ring_holds(probe->window)) {
        spectral_work.probe_lost++;
    } else {
        unsigned slot = 0;
        while (slot < RX_CANDIDATES && RX_CONTEXTS[slot].pending)
            slot++;
#if SPECTRAL_PHASE
        if (slot == RX_CANDIDATES) {
            /* A spare timing attempt may yield to a new arrival while the
             * primary attempt for its packet still has a context. */
            for (unsigned i = 0; i < RX_CANDIDATES && slot == RX_CANDIDATES; i++) {
                const struct rx_candidate *alt = &RX_CONTEXTS[i];
                if (!alt->fixed_clock)
                    continue;
                for (unsigned j = 0; j < RX_CANDIDATES; j++) {
                    const struct rx_candidate *primary = &RX_CONTEXTS[j];
                    if (primary->pending && !primary->fixed_clock &&
                        primary->stage == P_SYMBOLS && same_sync(alt, primary)) {
                        slot = i;
                        break;
                    }
                }
            }
        }
#endif
        if (slot == RX_CANDIDATES)
            return 0;
        if (!tracking_probe(probe->window, probe->bin)) {
            rx = &RX_CONTEXTS[slot];
            rx->acquisition_bin = RX_BIN(probe->bin - probe->window);
            rx->t_app0 = probe->window - probe->bin;
            dm.chain_ratio = sqrtf((float)probe->score / SPECTRAL_POWER_ONE);
#if SPECTRAL_PHASE
            rx->phase_cfo = probe->cfo;
            rx->phase_cfo_known = !isnan(probe->cfo);
            rx->phase_rotation = 0.0f;
#endif
            pending_start();
        }
    }
    spectral_work.probe_read = (spectral_work.probe_read + 1u) % RX_PROBES;
    spectral_work.probe_count--;
    return 1;
}
#else
/* One detector window over data the ring holds since the last call: 0 when
 * there is none. */
static int detect_step(void)
{
    unsigned w = dm.scan_abs;
    if ((int32_t)(dm.write_abs - (w + RX_N)) < 0)
        return 0;
    if (!ring_holds(w)) {
        /* the detector fell behind and the ring moved on: drop the window */
        dm.scan_abs += STRIDE;
        dm.chain = -1;
        dm.stat[LORA_STAT_SCAN_SKIP]++;
        return 1;
    }
    unsigned k = window(dm.ring[0], w, RX_DOWN, 0);
    float ratio = peak_ratio(k);
    if (ratio > dm.ratio_max)
        dm.ratio_max = ratio;
    unsigned d = RX_BIN(k - w); /* apparent start, mod N */
    TRACE("  detect window %u: bin %u ratio %.1f%s\n", w, k, ratio, dm.ac_hot ? ", hot" : "");
    if (ratio > LORA_DETECT_RATIO) {
        if (dm.chain >= 0 && fabsf(lora_wrapf((float)d - (float)dm.chain_d, RX_N)) <= 2.0f) {
            dm.chain++;
            dm.chain_q += ratio;
            if ((unsigned)dm.chain >= CHAIN_NEED(dm.preamble)) {
                dm.chain_ratio = dm.chain_q / (float)dm.chain;
                /* the train starts at w - d; lifted into the chain's first window */
                unsigned off = RX_BIN(0u - dm.chain_d);
                unsigned rel = RX_BIN(off - dm.chain_start);
                rx->t_app0 = dm.chain_start + rel;
                dm.chain = -1;
                pending_start();
            }
        } else {
            dm.chain = 1;
            dm.chain_d = d;
            dm.chain_start = w;
            dm.chain_q = ratio;
        }
    } else {
        dm.chain = -1;
    }
    dm.scan_abs += STRIDE;
#if LORA_DETECT_AC
    /* The windows are the expensive part, so a trigger ends as soon as there
     * is nothing left to find: a window without a trace of a tone (a preamble
     * the pre-detector fires on dechirps to twenty times the median and more)
     * while the metric is below its fire level. What fired has passed, so the
     * pre-detector arms again at once and fires anew on the next train. A
     * metric still above its level keeps the windows going - coherent but no
     * chirp yet, or a train just starting - up to the cap. (On the air: noise
     * fired the pre-detector about 13 times a second at the 0.30 level, and
     * each trigger spent all 24 windows on ratios of 2..4.) */
    if (ratio < LORA_DETECT_RATIO * 0.5f && !dm.ac_hot) {
        dm.ac_trig = 0;
        dm.ac_armed = 1;
    } else if (++dm.ac_trig_windows >= AC_MAX_WINDOWS) {
        dm.ac_trig = 0;
    }
#endif
    return 1;
}
#endif

/* ---- decoder of a pending frame ----------------------------------------- */

/* End of this candidate on the current receive grid. */
static uint32_t candidate_end(void)
{
    return rx->t_app + RX_LEAD_CHIPS(packet_preamble()) + rx->sym_i * RX_N;
}

static void frame_done(uint32_t end)
{
#if LORA_SPECTRAL_RX
    (void)end;
#else
    if ((int32_t)(end - dm.scan_abs) > 0)
        dm.scan_abs = end - end % STRIDE;
    dm.chain = -1;
#endif
    rx->pending = 0;
}

#if LORA_SPECTRAL_RX
/* Only use the previous packet while it is still in the same continuous
 * history. No assumption of adjacency for the first decode. */
static inline int recent_boundary(void)
{
    return dm.require_crc && dm.results_n && ring_holds(dm.last_crc_end) &&
           (int32_t)(dm.last_crc_end - spectral_work.history_start) >= 0;
}
#endif

static void commit_result(const lora_result *candidate, uint32_t end);

static void restart_symbols(void);

static void detection_failed(void)
{
#if RX_PHASE_RETRY
    if (rx->saved_kind == SAVE_REPAIRED) {
        commit_result(&rx->saved_frame, rx->saved_end);
        return;
    }
    /* A timing adjustment derived from inter-chirp phase must also
     * apply to the header. Reuse only a confirmed carrier branch and
     * an earlier checked header, with no pending search work. */
    if (rx->stage == P_SYMBOLS && rx->cand == TRACK_DC_RETRY && rx->aligned_retry_ok &&
        rx->clock_tracking && dm.require_crc && rx->fec_sync_ok && !rx->fixed_clock &&
        !spectral_work.probe_count && ring_holds(rx->other_sfd)) {
        rx->cand = ALIGNED_RETRY;
        restart_symbols();
        return;
    }
    /* Reuse the checked SFD and header only after the centered grid
     * failed. The normal search and queued probes have priority. */
    if (rx->stage == P_SYMBOLS && rx->cand == DC_RETRY && rx->phase_probe_header &&
        dm.require_crc && rx->fec_sync_ok && !rx->fixed_clock &&
        !spectral_work.probe_count && ring_holds(rx->other_sfd)) {
        rx->cand = TRACK_DC_RETRY;
        restart_symbols();
        return;
    }
#endif
#if SPECTRAL_PHASE
    /* A strong tail can extend the next weak train backwards. If the
     * ordinary grids failed, refit once from the verified boundary.
     * Repeat sync verification and all header/CRC checks in this context.
     * lead == dm.preamble on the retry prevents another refit. */
    if ((rx->stage == P_SYMBOLS || rx->stage == P_PHASE_CHECK || rx->stage == P_DC_CHECK) &&
        rx->lead > dm.preamble && dm.preamble >= 3u && !rx->fixed_clock &&
        !spectral_work.probe_count && recent_boundary()) {
        uint32_t expected = rx->t_grid + (rx->lead - dm.preamble) * RX_N;
        int32_t gap = (int32_t)(expected - dm.last_crc_end);
        int32_t half = (int32_t)RX_N / 2;
        if (gap >= -half && gap < half) {
            float quality = rx->quality;
            pending_start();
            rx->quality = quality;
            rx->phase_rotation = 0.0f;
            rx->observed_start = rx->t_app = dm.last_crc_end;
            rx->lead = dm.preamble;
            rx->observed = 1u;
            rx->stage = P_AFTER_SCAN;
            return;
        }
    }
#endif
#if RX_PREFIX_RETRY
    /* Once the ordinary search has failed, the beginning of a train
     * can still give a better boundary than its last visible chip.
     * With an existing sync boundary use it only for a weak signal. */
    if (dm.preamble == 8u && dm.require_crc && rx->clock_tracking &&
        !spectral_work.probe_count && rx->observed >= 5u &&
        (rx->stage == P_FIND_SYNC || rx->stage == P_SCANBACK || rx->stage == P_SFD) &&
        ring_holds(rx->observed_start)) {
        rx->t_grid = rx->observed_start;
        rx->lead = 8u;
        rx->clock_index = 0;
        rx->stage = P_PREFIX;
        return;
    }
    if ((rx->stage == P_SYMBOLS || rx->stage == P_DC_CHECK || rx->stage == P_PHASE_CHECK ||
         rx->stage == P_SYNC_VERIFY || rx->stage == P_SFD_VERIFY) &&
        dm.preamble == 8u && dm.require_crc && !rx->fixed_clock && rx->clock_tracking &&
        !spectral_work.probe_count && rx->snr_db < 0.0f && rx->lead >= 2u && rx->lead <= 10u &&
        rx->cand < PREFIX_RETRY &&
        ring_holds(rx->t_grid + (rx->lead - 7u) * RX_N)) {
        rx->clock_index = 0;
        rx->stage = P_PREFIX;
        return;
    }
#endif
    dm.stat[LORA_STAT_FAILED]++;
    frame_done(candidate_end());
    TRACE("lora: detection failed (stage %u, candidate %u)\n", rx->stage, rx->cand);
}

#if LORA_SPECTRAL_RX
static int same_sync(const struct rx_candidate *a, const struct rx_candidate *b)
{
    int32_t dt = (int32_t)(a->t_frame + a->lead * RX_N - b->t_frame - b->lead * RX_N);
    return dt >= -3 && dt <= 3 && fabsf(a->fc - b->fc) <= 3.0f;
}
#endif

static void commit_result(const lora_result *candidate, uint32_t end)
{
#if LORA_SPECTRAL_RX
    /* Independent peaks can converge on the same SFD even when they
     * observed different amounts of the beginning of the preamble. */
    uint32_t sync = rx->t_frame + rx->lead * RX_N;
#if SPECTRAL_PHASE && defined(LORA_RX_CFO_BRANCH)
    if (candidate->flags & LORA_RESULT_CRC_OK) {
        sync = candidate->start_chip + rx->lead * RX_N;
        if (rx->observed)
            sync += rx->t_grid - rx->observed_start;
    }
#endif
    for (unsigned i = 0; i < dm.results_n; i++) {
        const lora_result *previous = &RX_RESULTS[i];
        int32_t dt = (int32_t)(sync - dm.result_sync[i]);
        int32_t df = candidate->cfo_hz - previous->cfo_hz;
        int32_t bin_hz = LIVE_BW_HZ / RX_N;
#if RX_OUTER_BAND
        /* Independent alignments of the same CRC frame can differ
         * by slightly over one bin even at the same sync instant. */
        if (bandwidth_hz == NBLORA_BW_DEFAULT && (candidate->flags & LORA_RESULT_CRC_OK))
            bin_hz *= 2;
#endif
        int same_grid = dt >= -3 && dt <= 3 && df >= -bin_hz && df <= bin_hz;
#if RX_OUTER_BAND
        /* Decimation to one sample per chip aliases carriers one BW apart.
         * Require the same sync instant, a full CRC payload comparison below
         * and agreement within one bin after folding this ambiguity. */
        if (!same_grid && dt == 0 && bandwidth_hz == NBLORA_BW_DEFAULT &&
            candidate->len >= 8u && (candidate->flags & LORA_RESULT_CRC_OK)) {
            int32_t residual = (df < 0 ? -df : df) - (int32_t)LIVE_BW_HZ;
            same_grid = residual >= -bin_hz / 2 && residual <= bin_hz / 2;
        }
#endif
#if SPECTRAL_PHASE && defined(LORA_RX_CFO_BRANCH)
        /* Two SFD peaks can place the same upchirp on different timing
         * grids. One chip of delay then adds one bin of carrier. Check
         * the invariant tone before comparing complete CRC payloads.
         * Keep independent transmissions and short messages separate. */
        int32_t half = (int32_t)RX_N / 2;
        if (!same_grid && dt >= -half && dt <= half && candidate->len >= 8u &&
            (candidate->flags & LORA_RESULT_CRC_OK)) {
            int32_t bw = (int32_t)LIVE_BW_HZ;
            int32_t residual = df * (int32_t)RX_N - dt * bw;
            same_grid = residual >= -bw && residual <= bw;
        }
#endif
        if (same_grid && previous->len == candidate->len &&
            (previous->flags & LORA_RESULT_CRC_OK) == (candidate->flags & LORA_RESULT_CRC_OK) &&
            !memcmp(previous->payload, candidate->payload, candidate->len)) {
            frame_done(end);
            return;
        }
    }
    if (dm.require_crc && (!recent_boundary() || (int32_t)(end - dm.last_crc_end) > 0))
        dm.last_crc_end = end;
    dm.result_sync[dm.results_n < LORA_KEEP ? dm.results_n : LORA_KEEP - 1u] = sync;
#if SPECTRAL_PHASE
    if (candidate->flags & LORA_RESULT_CRC_OK) {
        for (unsigned i = 0; i < RX_CANDIDATES; i++) {
            struct rx_candidate *other = &RX_CONTEXTS[i];
            if (other != rx && other->pending && (other->fixed_clock || rx->fixed_clock) &&
                (other->stage == P_CLOCK || other->stage == P_SYMBOLS) && same_sync(rx, other))
                other->pending = 0;
        }
    }
#endif
#endif
    dm.stat[LORA_STAT_DECODED]++;
    const unsigned slot = dm.results_n < LORA_KEEP ? dm.results_n : LORA_KEEP - 1u;
    lora_result *f = &RX_RESULTS[slot];
    if (dm.results_n < LORA_KEEP)
        dm.results_n++;
    *f = *candidate;
#ifdef GLORA_AIR14
    if (air14_count()) {
        lora_result *out = air14_push();
        if (out) *out = *candidate;
    }
#endif
    if (record_hook)
        record_hook(f, slot);
    frame_done(end);
}

static void frame_lost(void)
{
    dm.stat[LORA_STAT_LOST]++;
    TRACE("lora: frame lost, the ring overtook it (stage %u, candidate %u)\n", rx->stage, rx->cand);
    frame_done(candidate_end());
}

static void pending_start(void)
{
    rx->pending = 1;
    rx->stage = P_SCANBACK;
    rx->t_app = rx->t_app0;
    rx->quality = dm.chain_ratio;
    rx->saved_kind = SAVE_NONE;
#if LORA_SPECTRAL_RX
    rx->phase_probe_header = 0;
    rx->phase_probe = 0;
    rx->stage = P_FIND_SYNC;
#if LORA_RX_SYNC_TAIL
    rx->probe_sync.sync = rx->probe_sync.line = 0.0f;
    rx->probe_sync.step = rx->probe_sync.confirmed = 0;
#if RX_PAIR_RETRY
    rx->probe_sync.pair_score = 0.0f;
    rx->probe_sync.deferred = 0;
#endif
#endif
    rx->sync_scan = rx->t_app0 - 3u * RX_N;
    uint32_t oldest = spectral_work.history_start;
    if (dm.write_abs - oldest > RX_HISTORY_CHIPS - 9u)
        oldest = dm.write_abs - (RX_HISTORY_CHIPS - 9u);
    int32_t missing = (int32_t)(oldest - rx->sync_scan);
    if (missing > 0)
        rx->sync_scan += ((unsigned)missing + RX_N - 1u) / RX_N * RX_N;
    rx->lead = rx->quiet = rx->observed = rx->sync_previous = 0;
    rx->bridged = 0;
    rx->sfd_symbol = 0;
    rx->preamble_noise = 0.0f;
#if SPECTRAL_PHASE
    rx->clock_up = rx->clock_delay = rx->clock_ref = 0.0f;
#if defined(ESPDR_STANDARD_PHY) && LORA_RX_PRECISION
    rx->clock_tracking = !lora_demod_clock_trim();
#else
    rx->clock_tracking = 1;
#endif
    rx->clock_high_confidence = 0;
    rx->fixed_clock_reserved = rx->fixed_clock = 0;
#endif
#endif
    rx->saw_crc_header = 0;
    rx->cand = rx->sym_i = 0;
    rx->best_cand_score = -1.0f;
#if !LORA_SPECTRAL_RX
    dm.stat[LORA_STAT_DETECTED]++;
#endif
#if LORA_DETECT_AC
    dm.ac_trig = 0;
#endif
#if LORA_SYNC_BERNIER
    rx->lam_r = 0; /* the preamble windows start here; the audited flow clears them behind its sync search */
    rx->lam = 0;
    rx->lam_ref = 0;
#endif
    TRACE("lora: chain fired at chip %u, mean ratio %.1f\n", rx->t_app0, rx->quality);
}

/* rot[n] = exp(-2j*pi*lam*n/N): step by step, the steps are small */
static void rot_build(float lam)
{
#if LORA_RX_Q15
    lora_dsp_build_rotation(&RX_DSP, lam, rx->rot);
#else
    float ar = 1.0f, ai = 0.0f, sc, ss;
    lora_cossin(-2.0f * (float)M_PI * lam / RX_N, &sc, &ss);
    for (unsigned n = 0; n < RX_N; n++) {
        rx->rot[2 * n] = ar;
        rx->rot[2 * n + 1] = ai;
        float t = ar * sc - ai * ss;
        ai = ai * sc + ar * ss;
        ar = t;
    }
#if LORA_FFT_AES3
    lora_dsp_cache_rotation(&RX_DSP, rx->rot, rx->q_rot);
#endif
#endif
}

/* Candidate rx->cand as (decimation phase, lambda), and under LORA_SYNC_BERNIER
 * also its symbol offset and window base. The phases interleave - one 250 ksps
 * sample apart, half a chip - and phase 1's windows see the tone half a bin
 * higher. The ring is shorter than a long frame and a retry re-reads it from
 * the start, so the likeliest candidates have to come first. */
static void cand_params(unsigned *phase, float *lam)
{
#if LORA_SYNC_BERNIER
    /* round the frame's own grid: the other ring and a one-bin offset of every
     * value first - those no rotation can stand in for - then the rotation
     * moved in steps of a tenth of a bin to three tenths either way: a
     * stepped chirp whose frequency writes run late puts some symbol values
     * next to a decision boundary, where only a rotation of the right size
     * reads them all; then the two branches of the SFD's 64-bin ambiguity
     * (the timing and the carrier offset by 64 bins, which is 64 chips) and
     * a quarter-bin rotation on the other ring */
    static const int8_t dk[14] = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, -1, 1, 0, 0 };
    static const uint8_t dr[14] = { 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1 };
    static const float dl[14] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.1f, -0.1f, 0.2f, -0.2f, 0.3f, -0.3f,
                                  0.0f, 0.0f, 0.25f, -0.25f };
    static const int8_t ds[14] = { 0, 0, 1, -1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
    unsigned attempt = rx->cand;
#if RX_PHASE_RETRY
    /* Extra retries reuse the aligned grid, outside the table indices. */
    if (attempt >= PHASE_RETRY)
        attempt = 0;
#endif
    float fine_rotation = 0.0f;
#if SPECTRAL_PHASE
    if (rx->phase_rotation != 0.0f && attempt >= 4u) {
        if (attempt == 4u) {
            attempt = 0;
            fine_rotation = rx->phase_rotation;
        } else {
            attempt--;
        }
    }
#endif
#if LORA_RX_COHERENT
    /* After a validated CRC header, reuse the first one-bin retry for
     * a phase-aware reading on the aligned grid. Keep the retry count. */
    if (current_erasures()->coherent)
        attempt = 0;
#endif
    unsigned r = rx->phase_first ^ dr[attempt];
    float a = rx->a + (RX_N / 2.0f) * (float)dk[attempt];
    int shift = r && rx->e < 0.0f ? -1 : 0; /* ring 1 lies half a chip later */
    float tone = rx->tone + a + (float)shift + 0.5f * (float)r + dl[attempt] + fine_rotation;
    int whole = lora_lrintf(tone);
    *phase = r;
    *lam = tone - (float)whole;
    rx->symoff = RX_BIN(whole + ds[attempt]);
    rx->t_app = (uint32_t)((int32_t)rx->t_grid + lora_lrintf(a) + shift);
#elif LORA_TIMING_PHASE
    /* the frame's own grid first, both grids at the measured offset, then the
     * offsets in step with their distance; ring 1's windows lie half a chip
     * later, so its tone sits half a bin higher: rotation lam0 + 0.5 */
    static const unsigned other[14] = { 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1 };
    static const float dlam[14] = { 0.0f, 0.0f, 0.5f, -0.5f, -0.5f, 0.5f, 1.0f, -1.0f, -1.0f, 1.0f,
                                    1.5f, -1.5f, -1.5f, 1.5f };
    *phase = other[rx->cand] ^ rx->phase_first;
    *lam = rx->lam0 + dlam[rx->cand] + (*phase ? 0.5f : 0.0f);
#elif LORA_CAND_REFERENCE_ORDER
    *phase = rx->cand / 7u;
    *lam = rx->lam0 + dlam_ref[rx->cand % 7u];
#else
    *phase = rx->cand & 1u;
    *lam = rx->lam0 + dlam_tab[rx->cand >> 1u] + (*phase ? -0.5f : 0.0f);
#endif
}

static void restart_symbols(void)
{
#ifdef GLORA_AIR14
    if (dm.split && dm.require_crc && air14_ready()) {
        air14_offer(rx->t_frame + RX_LEAD_CHIPS(rx->lead), rx->fc, 2 * rx->e,
                rx->quality, rx->t_frame, rx->phase, rx->snr_db);
        frame_done(rx->t_frame);
        return;
    }
#endif
    rx->stage = P_SYMBOLS;
    rx->sym_i = 0;
    rx->collected = 0;
    rx->nib_len = 0;
    rx->first = 1;
    rx->cand_score = 0.0f;
#if LORA_RX_IMPULSE
    rx->impulse_floor = 0;
#endif
#if LORA_CR1_ERASURES
    struct rx_erasures *erasures = current_erasures();
#if LORA_RX_COHERENT
    erasures->coherent = rx->cand == 2u && dm.require_crc && rx->saw_crc_header && rx->fec_sync_ok;
    /* Spend one existing retry on the aligned grid. SF8 needs its
     * early one-bin alternatives for frames with residual drift. Keep
     * them on every SF for strong signals near the passband edge. */
    if (dm.require_crc && rx->saw_crc_header && rx->fec_sync_ok &&
        (rx->snr_db < 0.0f || fabsf(rx->fc) < RX_N * 0.18f) &&
        rx->cand == (RX_SF == 8 ? 13u : 3u))
        erasures->coherent = 2u;
#if RX_PHASE_RETRY
    if (rx->cand >= PHASE_RETRY)
        erasures->coherent = 2u;
#endif
#endif
    erasures->count = 0;
#if LORA_RX_SOFT_FEC
    erasures->corrected_bits = erasures->bad_tail = 0;
#endif
#if LORA_RX_WEAK_CR1
    erasures->weak_count = erasures->tail_syndrome = 0;
#endif
    erasures->tail_unconfirmed = 0;
#endif
    cand_params(&rx->phase, &rx->lam);
    rot_build(rx->lam);
#if SPECTRAL_PHASE
    rx->clock_rot = 0.0f;
    float phase_offset = rx->phase ? (rx->e < 0.0f ? -0.5f : 0.5f) : 0.0f;
    rx->timing_adjust = rx->e - phase_offset;
    rx->tone_adjust = 0.0f;
    rx->timing_rate = rx->tone_rate = 0.0f;
#if RX_PHASE_RETRY
    /* T = f - u. Keep the upchirp tone, adjust delay by the
     * fractional carrier residual measured between preamble chirps. */
    if (rx->cand == PHASE_RETRY || (rx->cand == ALIGNED_RETRY && rx->phase_cfo_known))
        rx->timing_adjust += lora_wrapf(rx->phase_cfo - rx->fc, 1.0f);
#endif
#endif
}

#if SPECTRAL_PHASE
/* An independent hypothesis for small clock errors. Preserve the aligned
 * grid while the other candidate tracks timing and carrier. Only CRC can
 * choose between them. Reserve it after the tracked header has a CRC. */
static __attribute__((noinline)) void start_fixed_clock(struct rx_candidate *tracking, struct rx_candidate *alternative)
{
    tracking->fixed_clock_reserved = 1;
#if LORA_RUNTIME_SF
    rx_coeff_t *rotation = alternative->rot;
#if !LORA_RX_Q15
    int16_t *q_rotation = alternative->q_rot;
#endif
#endif
    *alternative = *tracking;
#if LORA_RUNTIME_SF
    alternative->rot = rotation;
#if !LORA_RX_Q15
    alternative->q_rot = q_rotation;
#endif
#endif
    alternative->clock_tracking = alternative->clock_high_confidence = 0;
    alternative->fixed_clock = 1;
    alternative->phase_probe = 0;
    alternative->cand = 0;
    struct rx_candidate *previous = rx;
    rx = alternative;
    restart_symbols();
    rx = previous;
}

static __attribute__((noinline)) void reserve_fixed_clock(void)
{
    if (spectral_work.probe_count || !rx->clock_tracking || rx->fixed_clock_reserved || !rx->has_crc || rx->plen < 24u)
        return;
    for (unsigned i = 0; i < RX_CANDIDATES; i++) {
        struct rx_candidate *other = &RX_CONTEXTS[i];
        if (other == rx ||
            (other->pending && ((other->stage != P_CLOCK && other->stage != P_SYMBOLS) || !same_sync(rx, other))))
            continue;
        /* Two grids can recover the same CRC header. Do not evict the
         * stronger one to run a second clock on the weaker one. */
        if (other->pending && other->stage == P_SYMBOLS && other->saw_crc_header &&
            other->header_score > rx->header_score)
            continue;
        start_fixed_clock(rx, other);
        return;
    }
}
#endif

#if LORA_SPECTRAL_RX
enum { PHASE_PROBE_IDLE, PHASE_PROBE_OTHER, PHASE_PROBE_DONE };
#endif

static void candidate_fail(void)
{
    dm.stat[LORA_STAT_REJECTED]++;
    TRACE("  candidate %u (phase %u, lam %.3f) failed at symbol %u\n", rx->cand, rx->phase, rx->lam,
          rx->sym_i);
#if LORA_SPECTRAL_RX
    if (rx->phase_probe == PHASE_PROBE_OTHER) {
        rx->phase_probe = PHASE_PROBE_DONE;
        rx->cand = 0;
        restart_symbols();
        return;
    }
#endif
    unsigned attempts = 14u;
#if SPECTRAL_PHASE
    attempts += rx->phase_rotation != 0.0f;
#endif
#if RX_PHASE_RETRY
    /* Preserve the identity of a failed extra grid for detection_failed,
     * including a header mismatch that bypasses candidate_fail. */
    if (rx->cand >= DC_RETRY) {
        detection_failed();
        return;
    }
#endif
    if (++rx->cand >= attempts) {
#if RX_PHASE_RETRY
        if (RX_SF == 6 && rx->cand <= PHASE_RETRY && dm.require_crc && rx->saw_crc_header &&
            rx->snr_db < 0.0f && rx->fec_sync_ok && rx->phase_cfo_known && rx->clock_tracking &&
            !spectral_work.probe_count && fabsf(lora_wrapf(rx->phase_cfo - rx->fc, 1.0f)) < 0.34f) {
            rx->stage = P_PHASE_CHECK;
            return;
        }
        /* The ordinary grids and any phase retry have failed. Check
         * the other SFD before local centering on every spreading factor. */
        if (rx->cand <= DC_RETRY && dm.require_crc && rx->fec_sync_ok &&
            !rx->fixed_clock && !spectral_work.probe_count && ring_holds(rx->other_sfd)) {
            rx->stage = P_DC_CHECK;
            return;
        }
#endif
        if (rx->saved_kind == SAVE_NO_CRC && !rx->saw_crc_header)
            commit_result(&rx->saved_frame, rx->saved_end);
        else
            detection_failed();
        return;
    }
    restart_symbols();
}

static int read_payload(uint8_t *payload, const uint8_t *whitening)
{
    for (unsigned i = 0; i < rx->plen; i++)
        payload[i] = (rx->nib[5u + 2u * i] | (rx->nib[6u + 2u * i] << 4)) ^ whitening[i];
    if (!rx->has_crc)
        return 1;
    unsigned at = 5u + 2u * rx->plen;
    unsigned rxcrc = (unsigned)rx->nib[at] | ((unsigned)rx->nib[at + 1] << 4) |
                     ((unsigned)rx->nib[at + 2] << 8) | ((unsigned)rx->nib[at + 3] << 12);
    return rxcrc == lora_frame_crc(payload, rx->plen);
}

#if LORA_CR1_ERASURES
static void measure_cr1_symbol(unsigned position, float peak)
{
    struct rx_erasures *state = current_erasures();
    float energy = 0.0f;
    for (unsigned k = 0; k < RX_N; k++)
        energy += mag[k];
    if (position == 0 || energy > state->loudest) {
        state->symbol = position;
        state->loudest = energy;
        state->peak = peak;
    }
#if LORA_RX_WEAK_CR1
    /* A low peak relative to the whole spectrum marks an uncertain
     * symbol even in stationary noise. Avoid division in the hot path. */
    if (!position || peak * state->weakest_energy < state->weakest_peak * energy) {
        state->weakest = position;
        state->weakest_peak = peak;
        state->weakest_energy = energy;
    }
    /* The strongest bin is already represented in the interleaver.
     * Keep three alternate XOR masks with 8-bit spectrum-normalized losses. */
    unsigned top[4] = {0};
    for (unsigned k = 1; k < RX_N; ++k) {
        unsigned i = k < 4 ? k : 4;
        if (i == 4 && mag[k] <= mag[top[3]]) continue;
        while (i && mag[k] > mag[top[i - 1]]) {
            if (i < 4) top[i] = top[i - 1];
            --i;
        }
        if (i < 4) top[i] = k;
    }
    const float scale = 255.0f / (energy + 1e-12f);
    for (unsigned i = 0; i < 3; ++i) {
        unsigned other = top[i + 1];
        unsigned mask = RX_BIN(other - rx->symoff - 1u) ^ RX_BIN(top[0] - rx->symoff - 1u);
        mask ^= mask >> 1;
        state->flip[position][i] = (uint8_t)RX_BIN((mask << position) | (mask >> (RX_SF - position)));
        float gap = (mag[top[0]] - mag[other]) * scale;
        state->loss[position][i] = (uint8_t)(gap >= 255.f ? 255 : (unsigned)(gap + .5f));
    }
#endif
    state->total = position == 0 ? energy : state->total + energy;
}
static int can_record_erasure(void)
{
    /* Leave the block that carries the checksum intact. Repairing data
     * and its check bits with the same erasure would correlate them. */
    return current_erasures()->count < RX_ERASURE_PATCHES &&
           rx->nib_len + RX_SF <= 5u + 2u * rx->plen;
}

#if LORA_RX_WEAK_CR1 || LORA_RX_SOFT_FEC
/* Relative to the penultimate byte, nibbles 0,1 pair with 6,7 and
 * 2,3 with 4,5. The final two payload bytes enter this CRC by XOR. */
static inline int paired_tail_errors(unsigned m)
{
    return ((m & 3u) & (m >> 6)) || ((m & 12u) & (m >> 2));
}
#endif

#if LORA_RX_SOFT_FEC
/* One reliability per Gray bit. The most powerful competing bin with
 * that bit reversed sets the penalty. Weight diffuse spectra less. */
static RX_APP_CODE void measure_fec_symbol(unsigned column, unsigned k)
{
    struct rx_erasures *state = current_erasures();
    float second[8] = {0};
    float energy = 0.0f, floor_power = 0.0f;
    unsigned best = RX_BIN(k - rx->symoff - 1u);
    for (unsigned other = 0; other < (unsigned)RX_N; ++other) {
        float power = mag[other];
        energy += power;
        /* A bin below every existing competitor cannot affect a cost.
         * A stale minimum remains a valid lower bound. */
        if (!(other & 31u) && other) {
            floor_power = second[0];
            for (unsigned i = 1; i < RX_SF; ++i)
                if (second[i] < floor_power) floor_power = second[i];
        }
        if (power <= floor_power) continue;
        unsigned mask = best ^ RX_BIN(other - rx->symoff - 1u);
        mask ^= mask >> 1;
        while (mask) {
            unsigned bit = (unsigned)__builtin_ctz(mask);
            if (power > second[bit]) second[bit] = power;
            mask &= mask - 1u;
        }
    }
    float scale = 255.0f / (energy + 1e-12f);
    for (unsigned bit = 0; bit < RX_SF; ++bit) {
        unsigned row = (column + bit) % RX_SF;
        float cost = (mag[k] - second[bit]) * scale;
        state->reliability[row][column] = (uint8_t)(cost >= 255.0f ? 255u : (unsigned)(cost + .5f));
    }
}

/* On a failed first header, retain max-log bit costs on the other
 * sampling phase. Reduced headers append parity and zero before the
 * inverse Gray map. Both low binary bits are therefore zero before
 * the +1 symbol offset. SF6 uses all bins. No extra FFT or history. */
static RX_APP_CODE unsigned measure_header(unsigned column)
{
    unsigned rows = LORA_HEADER_ROWS(RX_SF);
    unsigned trim = RX_SF - rows;
    float power[8][2] = {{0}};
    float energy = 0.0f, peak = -1.0f;
    unsigned best = 0;
    for (unsigned i = 0; i < RX_N; ++i) {
        float p = mag[i];
        energy += p;
        unsigned g = RX_BIN(i - rx->symoff - 1u);
        if (trim && (g & 3u)) continue;
        if (p > peak) {
            best = i;
            peak = p;
        }
        g = (g ^ (g >> 1)) >> trim;
        for (unsigned j = 0; j < rows; ++j) {
            unsigned bit = (g >> j) & 1u;
            if (p > power[j][bit]) power[j][bit] = p;
        }
    }
    struct rx_erasures *state = current_erasures();
    for (unsigned j = 0; j < rows; ++j) {
        unsigned row = (column + j) % rows;
        float cost = 255.0f * fabsf(power[j][1] - power[j][0]) / (energy + 1e-12f);
        state->reliability[row][column] = (uint8_t)(cost + 0.5f);
    }
    return best;
}

/* Same generator as lora_hamming_encode for CR 4/6..4/8. Truncate
 * the parity columns on the right. Headers always use CR 4/8. */
static inline unsigned fec_word(unsigned nib, unsigned cr)
{
    return (((nib & 1u) ? 0x8bu : 0u) ^ ((nib & 2u) ? 0x4eu : 0u) ^
            ((nib & 4u) ? 0x2du : 0u) ^ ((nib & 8u) ? 0x17u : 0u)) >> (4u - cr);
}

/* A tie keeps the hard decision. */
static RX_APP_CODE unsigned soft_word(unsigned word, unsigned hard, unsigned cr, const uint8_t *loss)
{
    unsigned pick = hard, minimum = ~0u;
    for (unsigned v = 0; v < 16u; ++v) {
        unsigned changes = fec_word(v, cr) ^ word;
        unsigned cost = 0;
        while (changes) {
            unsigned col = 3u + cr - (unsigned)__builtin_ctz(changes);
            cost += loss[col];
            changes &= changes - 1u;
        }
        if (cost < minimum) {
            minimum = cost;
            pick = v;
        } else if (cost == minimum) {
            pick = hard; /* ambiguous soft minimum */
        }
    }
    return pick;
}

/* Among the legal words choose a unique minimum loss. Accumulate
 * one alternative for the entire timing hypothesis, never a CRC loop. */
static RX_APP_CODE void record_fec_block(const unsigned *words, unsigned first)
{
    struct rx_erasures *state = current_erasures();
    unsigned cr = rx->cr;
    uint32_t delta = 0;
    for (unsigned j = 0; j < RX_SF && first + j < rx->need; ++j) {
        unsigned hard = rx->nib[first + j];
        if (fec_word(hard, cr) == words[j]) continue;
        unsigned pick = soft_word(words[j], hard, cr, state->reliability[j]);
        if (first + j >= 1u + 2u * rx->plen) {
            /* Never patch the last two bytes or the CRC. Require soft
             * agreement there even for a repair earlier in the frame. */
            state->bad_tail |= 1u << (first + j - (1u + 2u * rx->plen));
            if (pick != hard) state->tail_unconfirmed = 1;
            continue;
        }
        delta |= (uint32_t)(hard ^ pick) << (4u * j);
    }
    if (delta) {
        for (uint32_t d = delta; d; d &= d - 1u)
            ++state->corrected_bits;
        if (state->count < RX_ERASURE_PATCHES)
            state->patches[state->count++] = (struct rx_erasure_patch){delta, (uint16_t)first};
        else
            state->corrected_bits = ~0u;
    }
}
#endif

static RX_APP_CODE int try_erasures(uint8_t *payload, const uint8_t *whitening)
{
    const struct rx_erasures *state = current_erasures();
    const struct rx_erasure_patch *patches = state->patches;
    unsigned count = state->count;
#if LORA_RX_WEAK_CR1
    /* Keep the existing burst-repair attempt intact. Never combine
     * it with weak guesses and never add another CRC attempt. */
    if (!count) {
        patches = state->weak;
        count = state->weak_count;
    }
#endif
    if (!count || state->tail_unconfirmed)
        return 0;
    for (unsigned i = 0; i < count; i++) {
        const struct rx_erasure_patch *patch = &patches[i];
        /* The final two data bytes enter the wire CRC by XOR. Avoid
         * validating a multi-bit column repair there with that CRC.
         * Patches are disjoint whole blocks preceding the CRC, so at
         * most one intersects these four rows. The overlap check keeps
         * the shift below 32 even on SF8. */
        unsigned suffix = 1u + 2u * rx->plen;
        if (rx->cr == 1u && (unsigned)patch->first + RX_SF > suffix) {
            unsigned skip = suffix > patch->first ? suffix - patch->first : 0u;
            uint32_t delta = patch->delta >> (4u * skip);
            if (delta & (delta - 1u))
                return 0;
        }
        for (unsigned row = 0; row < RX_SF; row++)
            rx->nib[patch->first + row] ^= (patch->delta >> (4u * row)) & 15u;
    }
    return read_payload(payload, whitening);
}
#endif

#if LORA_RX_COHERENT
/* A symbol changes a complete column of the diagonal interleaver.
 * The ordinary FEC scratch now holds four (row mask, cost) pairs per
 * symbol. Gray differences rotate by the transmitted column index. */
static RX_APP_CODE void column_peaks(unsigned col)
{
    struct rx_erasures *state = current_erasures();
    unsigned top[5] = {0};
    float sum = 0.0f;
    for (unsigned k = 0; k < RX_N; ++k) {
        sum += mag[k];
        if (k >= 5u && mag[k] <= mag[top[4]]) continue;
        unsigned i = k < 5u ? k : 4u;
        while (i && mag[k] > mag[top[i - 1u]]) {
            top[i] = top[i - 1u];
            --i;
        }
        top[i] = k;
    }
    float scale = 255.0f / (sum + 1e-12f);
    for (unsigned i = 0; i < 4u; ++i) {
        unsigned alt = top[i + 1u];
        unsigned mask = RX_BIN(top[0] - rx->symoff - 1u) ^ RX_BIN(alt - rx->symoff - 1u);
        mask ^= mask >> 1;
        state->reliability[col][2u * i] = (uint8_t)RX_BIN((mask << col) | (mask >> (RX_SF - col)));
        state->reliability[col][2u * i + 1u] = (uint8_t)((mag[top[0]] - mag[alt]) * scale + 0.5f);
    }
}

/* Assume at most one wrong symbol per block. All failing rows must
 * have the same syndrome, and one measured alternative must explain
 * their entire mask. Reject ambiguous minima before publishing. */
static RX_APP_CODE void repair_column(unsigned *acc)
{
    struct rx_erasures *state = current_erasures();
    unsigned cr = rx->cr, mask = 0, check = 0;
    for (unsigned j = 0; j < RX_SF; ++j) {
        unsigned w = acc[j];
        unsigned s = cr == 1u ? (unsigned)__builtin_parity(w) :
                     ((w ^ (w >> 2) ^ (w >> 3) ^ (w >> 4)) & 3u);
        if (!s) continue;
        if (check && s != check) state->invalid_column = 1;
        check = s;
        mask |= 1u << j;
        unsigned row = rx->nib_len + j;
        if (row >= 1u + 2u * rx->plen && row < rx->need)
            state->bad_tail |= 1u << (row - 1u - 2u * rx->plen);
    }
    if (!mask) return;
    unsigned choice = 0, minimum = 256;
    for (unsigned col = 0; col < 4u + cr; ++col) {
        /* The six check columns of CR 4/6 are 2,3,3,1,2,1. */
        if (cr == 2u && ((0x67eu >> (2u * col)) & 3u) != check) continue;
        for (unsigned i = 0; i < 8u; i += 2u) {
            if (state->reliability[col][i] != mask) continue;
            unsigned cost = state->reliability[col][i + 1u];
            if (cost < minimum) {
                minimum = cost;
                choice = 1u << (3u + cr - col);
            } else if (cost == minimum) choice = 0;
        }
    }
    if (!choice) {
        state->invalid_column = 1;
        return;
    }
    if (choice >> cr)
        for (unsigned m = mask; m; m &= m - 1u) ++state->corrected_bits;
    for (unsigned j = 0; j < RX_SF; ++j)
        if ((mask >> j) & 1u) acc[j] ^= choice;
}

static inline int use_column(void)
{
    return !rx->first && rx->has_crc && rx->cr <= 2u && current_erasures()->coherent == 2u;
}

#else
#define use_column() 0
#endif

/* Header check, dewhitening and CRC: stores the frame or moves on to the
 * next candidate. */
static RX_APP_CODE void pending_finish(void)
{
    unsigned h4, h5;
    lora_header_check(rx->nib, &h4, &h5);
    int header_ok = (unsigned)rx->nib[3] == h4 && (unsigned)rx->nib[4] == h5;

    uint8_t seq[LORA_DEM_MAX_PAYLOAD];
    lora_whitening_seq(seq, rx->plen);
    uint8_t payload[LORA_DEM_MAX_PAYLOAD];
    int crc_ok = read_payload(payload, seq);
    if (rx->has_crc)
        rx->saw_crc_header |= header_ok;
#if LORA_CR1_ERASURES
    int retry = rx->cr == 1u;
#if LORA_RX_WEAK_CR1
    /* LoRa XORs the final two data bytes into the high and low bytes
     * of the CRC respectively. Two matching errors can cancel exactly.
     * Paired parity failures invalidate this CRC even if hard and
     * soft decisions agree. A patch elsewhere cannot verify the tail. */
    if (retry && rx->has_crc && rx->plen >= 2u &&
        paired_tail_errors(current_erasures()->tail_syndrome)) {
        crc_ok = 0;
        retry = 0;
    }
#endif
#if LORA_RX_SOFT_FEC
    if (rx->cr > 1u && rx->has_crc && rx->fec_sync_ok) {
        const struct rx_erasures *state = current_erasures();
        unsigned m = state->bad_tail;
        retry = state->corrected_bits <= LORA_RX_FEC_BITS;
        if (paired_tail_errors(m)) {
            retry = 0;
            /* CR 4/6 cannot disambiguate all single-bit errors.
             * For 4/7 and 4/8 retain the soft disagreement check. */
            if (LORA_RX_VERIFY_SUFFIX && (rx->cr == 2u || state->tail_unconfirmed))
                crc_ok = 0;
        }
    }
#endif
#if LORA_RX_COHERENT
    /* A single CRC decision on this grid. Any two suspect nibbles
     * across the XOR-protected suffix are enough to reject it. */
    if (use_column()) {
        const struct rx_erasures *state = current_erasures();
        unsigned m = state->bad_tail;
        retry = 0;
        if (state->invalid_column || state->corrected_bits > LORA_RX_FEC_BITS || (m & (m - 1u)))
            crc_ok = 0;
    }
#endif
#if LORA_RX_WEAK_CR1 && LORA_RX_SOFT_FEC && LORA_RX_COHERENT && LORA_RX_SHORT_TRACK
    /* The hard and soft decisions disagree and both halves of the
     * XOR suffix have syndrome errors. On CR 4/5 prefer an available
     * clock-tracked reread. For CR 4/6 require at least three suspect
     * nibbles on a magnitude-only grid. Leave edge branches alone. */
    if (rx->has_crc && rx->cr <= 2u && fabsf(rx->fc) < 0.18f * RX_N &&
        (uint32_t)(rx->t_app + 1u - rx->t_frame) <= 1u) {
        const struct rx_erasures *state = current_erasures();
        unsigned tail = rx->cr == 1u ? state->tail_syndrome : state->bad_tail;
        if (state->tail_unconfirmed && (tail & 0x0fu) && (tail & 0xf0u)) {
            unsigned more = tail & (tail - 1u);
            int reread = rx->cr == 1u && rx->clock_tracking && rx->plen >= 12u && rx->plen < 24u &&
                         rx->cand == 0u && !rx->short_retry && ring_holds(rx->t_app + RX_LEAD_CHIPS(packet_preamble()));
            if (reread || (rx->cr == 2u && !state->coherent && (more & (more - 1u)))) {
                crc_ok = 0;
                retry = 0;
            }
        }
    }
#endif
#if RX_PHASE_RETRY
    /* A correction budget overflow can stop recording syndromes before
     * the XOR suffix. Require complete evidence and a clean suffix on
     * this grid. Do not search for a matching CRC. */
    if (rx->cand == DC_RETRY) {
        const struct rx_erasures *state = current_erasures();
        if (state->bad_tail || state->tail_unconfirmed || state->corrected_bits > LORA_RX_FEC_BITS)
            crc_ok = 0;
        retry = 0;
    }
#endif
#if RX_PHASE_RETRY
    int review = !crc_ok && retry && rx->cr == 2u && dm.require_crc &&
                 rx->fec_sync_ok && current_erasures()->corrected_bits >= 3u;
#endif
    if (header_ok && !crc_ok && retry)
        crc_ok = try_erasures(payload, seq);
#endif
#if LORA_RX_SHORT_TRACK
    /* A short frame may still drift by half a chip at SF8. Keep the
     * original grid first and retry it with feedback only after CRC
     * failure. Re-enter the pump between symbols, as for long frames. */
    if (header_ok && !crc_ok && rx->has_crc && rx->clock_tracking &&
        rx->plen >= 12u && rx->plen < 24u && rx->cand == 0u && !rx->short_retry &&
        ring_holds(rx->t_app + RX_LEAD_CHIPS(packet_preamble()))) {
        rx->short_retry = 1;
        restart_symbols();
        return;
    }
#endif
    if (!(crc_ok && header_ok)) {
        TRACE("  finish: crc_ok=%d header_ok=%d\n", crc_ok, header_ok);
        candidate_fail();
        return;
    }

    lora_result candidate;
    memset(&candidate, 0, sizeof(candidate));
    memcpy(candidate.payload, payload, rx->plen);
    candidate.len = (uint8_t)rx->plen;
    candidate.flags = (uint8_t)(LORA_RESULT_HEADER_OK | (rx->phase & 3u) << 2);
    if (rx->has_crc)
        candidate.flags |= LORA_RESULT_CRC_OK;
    candidate.snr_db_q2 = (int16_t)lora_lrintf(rx->snr_db * 4.0f);
    candidate.cfo_hz = (int32_t)lora_lrintf(rx->cfo_hz);
#if LORA_SYNC_BERNIER && SPECTRAL_PHASE && defined(LORA_RX_CFO_BRANCH)
    /* Up/down tones resolve carrier modulo BW/2. A validated payload
     * identifies the timing branch. Use T = f - u on that branch even
     * when the first grid rounded the carrier to the opposite edge. */
    int32_t branch = 0;
    if (rx->has_crc) {
        int32_t offset = (int32_t)(rx->t_app - rx->t_frame);
        int32_t half = (int32_t)RX_N / 2;
        if (offset > half / 2 || offset < -half / 2)
            branch = offset > 0 ? half : -half;
        float carrier = lora_wrapf(rx->tone + rx->u + (float)branch, (float)RX_N);
#if RX_OUTER_BAND
        if (rx->opposite_phase)
            carrier += carrier < 0.0f ? RX_N : -(float)RX_N;
#endif
        candidate.cfo_hz = (int32_t)lora_lrintf(carrier * (LIVE_BW_HZ / RX_N));
    }
#endif
    candidate.quality_q4 = (uint16_t)(rx->quality * 16.0f + 0.5f);
#if LORA_SYNC_BERNIER
    candidate.start_chip = rx->t_frame;
#if SPECTRAL_PHASE && defined(LORA_RX_CFO_BRANCH)
    candidate.start_chip += (uint32_t)branch;
#endif
#if LORA_SPECTRAL_RX
    if (rx->observed) {
        /* Prefer a verified train to coarse observations inside preceding
         * data. Preserve the sync instant, even for longer preambles. */
        if (recent_boundary() && rx->lead >= dm.preamble) {
            int32_t half = (int32_t)RX_N / 2;
            uint32_t first = candidate.start_chip;
            uint32_t observed = first + rx->observed_start - rx->t_grid;
            if ((int32_t)(observed - dm.last_crc_end) < -half) {
                int32_t gap = (int32_t)(first - dm.last_crc_end);
                /* A partial long train after the boundary is also
                 * consistent with overlapping transmitters. */
                if (gap >= -half && (rx->lead == dm.preamble || gap < half))
                    rx->observed_start = rx->t_grid;
                else {
                    uint32_t extra = (rx->lead - dm.preamble) * RX_N;
                    int32_t nominal = (int32_t)(first + extra - dm.last_crc_end);
                    if (nominal >= -half && nominal < half)
                        rx->observed_start = rx->t_grid + extra;
                }
            }
        }
        candidate.start_chip += rx->observed_start - rx->t_grid;
    }
#endif
#else
    candidate.start_chip = rx->t_app;
#endif
    if (!rx->has_crc) {
        /* Without a payload CRC a wrong phase/lambda can still produce a
         * header-valid frame. Decode every candidate and keep the one with
         * the strongest aggregate symbol peak. */
        if (rx->saved_kind == SAVE_NONE || rx->cand_score > rx->best_cand_score) {
            rx->saved_frame = candidate;
            rx->saved_end = candidate_end();
            rx->best_cand_score = rx->cand_score;
            rx->best_no_crc_header_score = rx->header_score;
            rx->best_no_crc_symbols = rx->sym_i;
            rx->saved_kind = SAVE_NO_CRC;
        }
        candidate_fail();
        return;
    }
#if RX_PHASE_RETRY
    /* Several CR 4/6 bit repairs can form a different CRC-valid word.
     * Prefer one centered read without soft patches on the same short
     * frame. Keep the original result if the reread cannot confirm a
     * frame. Never iterate over alternate payloads to satisfy the CRC. */
    if (review && rx->cand != PREFIX_RETRY && rx->plen < 24u && !rx->fixed_clock &&
        !spectral_work.probe_count &&
        ring_holds(rx->other_sfd)) {
        rx->saved_frame = candidate;
        rx->saved_end = candidate_end();
        rx->saved_kind = SAVE_REPAIRED;
        rx->stage = P_DC_CHECK;
        return;
    }
#endif
    commit_result(&candidate, candidate_end());
    TRACE("lora: decoded %u bytes, phase %u\n", rx->plen, rx->phase);
}

#if SPECTRAL_PHASE
/* Interpolate the two half-chip phases on this packet's clock. Over one
 * window the offset changes by at most 0.026 chip at the supported rates. */
static const int8_t *clock_window(uint32_t at, unsigned phase, int fraction)
{
    if (!fraction)
        return history_samples(dm.ring[phase], at, RX_N, win_gather);

    const int8_t *even = history_samples(dm.ring[phase], at, RX_N + 1u, spectral_work.clock_seam[0]);
    const int8_t *odd = history_samples(dm.ring[phase ^ 1u], at - (phase == 0u), RX_N + 2u,
                                        spectral_work.clock_seam[1]);
    int8_t *corrected = spectral_work.clock_corrected;
    float f = (float)fraction / 1024.0f;
    float h = f * (1.0f - f);
    int a = lora_lrintf(-512.0f * h * (1.0f - f));
    const int d = lora_lrintf(-512.0f * h * f);
    int c = lora_lrintf(1024.0f * f * (1.0f + (1.0f - f) * (-0.5f + 1.5f * f)));
    const int b = 1024 - a - c - d;
#if RX_OUTER_BAND
    /* Carriers one BW apart agree on the chip grid and differ by
     * half a turn on the other grid. Align only the interpolator taps. */
    if (rx->opposite_phase) {
        a = -a;
        c = -c;
    }
#endif
    for (unsigned j = 0; j < 2u * RX_N; j++) {
        int sample = (a * odd[j] + b * even[j] + c * odd[j + 2u] + d * even[j + 2u] + 512) >> 10;
        if (sample < -127)
            sample = -127;
        if (sample > 127)
            sample = 127;
        corrected[j] = (int8_t)sample;
    }
    return corrected;
}

/* The decoded upchirp has a known frequency wrap. Consecutive projections
 * on either side measure the remaining tone error. The phase discontinuity
 * between sides, after removing that tone, measures the timing error. */
static int clock_projection(const int8_t *samples, unsigned bin, unsigned start, float *re, float *im)
{
    const unsigned block = RX_N / 8u;
    int32_t pr = 0, pi = 0, energy = 0;
    for (unsigned j = start; j < start + block; j++) {
        int32_t a = samples[2u * j], q = samples[2u * j + 1u];
        int32_t c = RX_ROT_Q15(rx)[2u * j], d = RX_ROT_Q15(rx)[2u * j + 1u];
        int32_t rr = (a * c - q * d) >> 12, ri = (a * d + q * c) >> 12;
        unsigned index = RX_BIN(bin * j);
        const int16_t *tw = RX_DSP.q_tw[index & (RX_N / 2u - 1u)];
        int32_t tr = rr * tw[0] - ri * tw[1], ti = rr * tw[1] + ri * tw[0];
        int sign = index < RX_N / 2u ? 1 : -1;
        pr += sign * (tr >> 12);
        pi += sign * (ti >> 12);
        energy += rr * rr + ri * ri;
    }
    *re = (float)pr;
    *im = (float)pi;
    /* A single projection's coherence is unreliable at the SNR at which
     * a full-symbol FFT still resolves a bin. The loop limits within-symbol
     * tone error and averages successive phase observations. */
    return energy != 0;
}

static float phase_difference(float ar, float ai, float br, float bi)
{
    return atan2f(bi * ar - br * ai, br * ar + bi * ai) * (1.0f / (2.0f * (float)M_PI));
}

static inline float clock_limit(float value, float limit)
{
    if (value > limit)
        return limit;
    if (value < -limit)
        return -limit;
    return value;
}

static void track_payload_clock(const int8_t *samples, unsigned bin, float correction)
{
    const unsigned block = RX_N / 8u, guard = RX_N / 16u;
    unsigned wrap = RX_N - RX_BIN(bin - rx->symoff);
    unsigned left = wrap >= RX_N / 2u;
    unsigned first = left ? guard : wrap + guard;
    unsigned last = (left ? wrap : RX_N) - guard - block;
    float ar, ai, br, bi;
    if (!clock_projection(samples, bin, first, &ar, &ai) ||
        !clock_projection(samples, bin, last, &br, &bi))
        return;
    float tone = phase_difference(ar, ai, br, bi) * (float)RX_N / (float)(last - first);
    if (fabsf(tone) >= 0.49f)
        return;
    float error = tone + rx->clock_rot - correction;
    /* SF6 has only eight samples per projection. On the outer carrier
     * branch their noisy phase estimates can drive the loop off a long
     * packet. Reduce loop gains there, retaining independent estimates
     * of the tone and sampling clock. symoff is the selected FFT bin. */
    int outer_sf6 = 0;
#if defined(ESPDR_STANDARD_PHY) && defined(LORA_RX_CFO_BRANCH)
    outer_sf6 = RX_SF == 6 && bandwidth_hz == NBLORA_BW_DEFAULT &&
                rx->symoff > RX_N / 4u && rx->symoff < 3u * RX_N / 4u;
#endif
    rx->tone_adjust += (outer_sf6 ? 0.12f : 0.24f) * error;
    rx->tone_rate = clock_limit(rx->tone_rate + (outer_sf6 ? 0.002f : 0.012f) * error, 0.034f);

    if (wrap >= block + 2u * guard && wrap <= RX_N - block - 2u * guard) {
        unsigned other = left ? RX_N - guard - block : guard;
        float re, im;
        if (clock_projection(samples, bin, other, &re, &im)) {
            int distance = (int)other - (int)first;
            float jump = lora_wrapf(phase_difference(ar, ai, re, im) - tone * ((float)distance / RX_N), 1.0f);
            float error = left ? jump : -jump;
            rx->timing_adjust += (outer_sf6 ? 0.10f : 0.21f) * error;
            float gain = outer_sf6 ? 0.25f * CLOCK_TIMING_GAIN : CLOCK_TIMING_GAIN;
            float rate = rx->clock_delay + rx->timing_rate + gain * error;
            rx->timing_rate = clock_limit(rate, CLOCK_RANGE) - rx->clock_delay;
            TRACE("loop sym %u: tone %+.3f rate %+.4f | jump %+.3f timing %+.3f chips, rate %+.4f\n",
                  rx->sym_i, tone, rx->tone_rate, error, rx->timing_adjust, rx->timing_rate);
        }
    }
}
#endif

struct symbol_window {
    uint32_t at, oldest;
    unsigned phase, extra;
#if SPECTRAL_PHASE
    int position, fraction;
    unsigned use_clock;
#endif
};

static inline struct symbol_window symbol_window(void)
{
    struct symbol_window w = {
        .at = rx->t_app + RX_LEAD_CHIPS(packet_preamble()) + rx->sym_i * RX_N,
        .phase = rx->phase,
    };
#if SPECTRAL_PHASE
    w.use_clock = rx->clock_tracking && (rx->clock_high_confidence || (!rx->first && rx->has_crc));
#if RX_PHASE_RETRY
    if (rx->cand >= ALIGNED_RETRY)
        w.use_clock = 1;
#endif
    if (w.use_clock) {
        w.position = lora_lrintf(2048.0f * (rx->clock_delay * (float)rx->sym_i + rx->timing_adjust));
        int ticks = (int)w.phase + (w.position >> 10);
        w.at += (uint32_t)(ticks >> 1);
        w.phase = (unsigned)ticks & 1u;
        w.fraction = w.position & 1023;
        if (w.fraction < 16)
            w.fraction = 0;
        w.extra = w.fraction != 0;
    }
#endif
    w.oldest = w.at - (w.extra && w.phase == 0u);
    return w;
}

static inline int symbol_window_ready(struct symbol_window w)
{
    return (int32_t)(dm.write_abs - w.at) >= (int32_t)(RX_N + w.extra);
}

#if LORA_RX_IMPULSE
/* Leave shared history intact. Each payload retry has its own running
 * power estimate. Sync windows use only their local distribution.
 * One energy per eight chips, at most 32 groups for SF8. */
static RX_APP_CODE const int8_t *weight_impulses(const int8_t *samples, unsigned *background)
{
    unsigned energy[LORA_STORAGE_N / 8], sorted[LORA_STORAGE_N / 8];
    unsigned groups = RX_N / 8u;
    if (!groups)
        return samples;
    unsigned low = ~0u, high = 0;
    for (unsigned i = 0; i < groups; ++i) {
        unsigned e = 0;
        const int8_t *p = samples + 16u * i;
        for (unsigned j = 0; j < 16u; ++j)
            e += (unsigned)(p[j] * p[j]);
        energy[i] = e;
        if (e < low) low = e;
        if (e > high) high = e;
    }
    /* A single acquisition window has no prior. Skip sorting whenever
     * the strongest group is already below four times the median. */
    if (!background) {
        if (high < 4u * low || !high)
            return samples;
        unsigned below = 0;
        for (unsigned i = 0; i < groups; ++i)
            below += 4u * energy[i] <= high;
        if (below <= groups / 2u)
            return samples;
    }
    for (unsigned i = 0; i < groups; ++i) {
        unsigned e = energy[i];
        unsigned k = i;
        while (k && sorted[k - 1u] > e) {
            sorted[k] = sorted[k - 1u];
            --k;
        }
        sorted[k] = e;
    }

    /* A burst spanning most of a symbol can lift its median too.
     * Limit the upward step of the running estimate before averaging. */
    unsigned mid = sorted[groups / 2u];
    unsigned floor = background ? *background : 0u;
    unsigned ref = floor && floor < mid ? floor : mid;
    if (floor && mid > 2u * floor)
        mid = 2u * floor;
    if (background)
        *background = floor ? (7u * floor + mid + 4u) / 8u : mid;
    if (!ref || sorted[groups - 1u] < 4u * ref)
        return samples;

    /* Inverse power weighting in Q10. Each energy is at most 16*128^2.
     * clock_window may already have interpolated into this same buffer. */
    int8_t *dst = spectral_work.clock_corrected;
    for (unsigned i = 0; i < groups; ++i) {
        unsigned at = 16u * i;
        if (energy[i] <= 2u * ref) {
            if (dst != samples)
                memcpy(dst + at, samples + at, 16u);
            continue;
        }
        int gain = (int)((2048u * ref) / energy[i]);
        for (unsigned j = at; j < at + 16u; ++j)
            dst[j] = (int8_t)((samples[j] * gain + 512) >> 10);
    }
    return dst;
}
#endif

#if LORA_RX_COHERENT
static inline struct rx_vector phase_product(struct rx_vector a, struct rx_vector b)
{
    return (struct rx_vector){a.x * b.x - a.y * b.y, a.y * b.x + a.x * b.y};
}

static inline struct rx_vector phase_unit(float x, float y)
{
    float norm = x * x + y * y;
    if (norm < 1e-12f)
        return (struct rx_vector){1.0f, 0.0f};
    float inv = 1.0f / sqrtf(norm);
    return (struct rx_vector){x * inv, y * inv};
}

/* Fit a local oscillator to the phase of successive hard FFT peaks.
 * The header initializes the loop. Never use revised decisions to steer
 * it. The original loop leaves the suffix alone. The joint retry
 * also projects the suffix and applies its own syndrome checks. */
static RX_APP_CODE unsigned phase_window(const int8_t *samples, struct symbol_window w)
{
    struct rx_erasures *state = current_erasures();
    int16_t *bins = spectral_work.phase_bins;
    unsigned k = window_samples(samples, RX_DOWN, rx->rot, NULL, RX_N, bins);
    struct rx_vector obs = phase_unit(bins[2u * k], bins[2u * k + 1u]);
    if (!rx->sym_i) {
        float initial = rx->fc;
#if RX_PHASE_RETRY
        if (rx->cand == PHASE_RETRY || (rx->cand == ALIGNED_RETRY && rx->phase_cfo_known))
            initial = rx->phase_cfo;
#endif
        lora_cossin(2.0f * (float)M_PI * lora_wrapf(initial, 1.0f), &state->advance.x, &state->advance.y);
        state->phase = obs;
        state->lock = 0.0f;
        return k;
    }
    struct rx_vector pred = phase_product(state->phase, state->advance);
    /* Undo the fractional-bin rotation and the shift of the sampling
     * instant for the loop, then project in the original FFT coordinates. */
    struct rx_vector rot;
    float angle = (float)M_PI * (rx->clock_rot - w.position * rx->fc / (1024.0f * RX_N));
    lora_cossin(angle, &rot.x, &rot.y);
    obs = phase_product(obs, rot);
    float dot = obs.x * pred.x + obs.y * pred.y;
    float cross = obs.y * pred.x - obs.x * pred.y;
    if (!rx->first && rx->has_crc && state->lock > 0.4f &&
        (state->coherent == 2u || rx->nib_len + RX_SF <= 1u + 2u * rx->plen)) {
        struct rx_vector ref = phase_product(pred, (struct rx_vector){rot.x, -rot.y});
        float peak = 0.0f;
        for (unsigned j = 0; j < RX_N; ++j) {
            float proj = ref.x * bins[2u * j] + ref.y * bins[2u * j + 1u];
            float value = 0.3f * mag[j] + (proj > 0.0f ? 0.7f * proj * proj : 0.0f);
            mag[j] = value;
            if (value > peak) {
                peak = value;
                k = j;
            }
        }
    }
    float gain = rx->sym_i == 1u && fabsf(dot) < 0.15f ? 0.25f : 0.10f;
    struct rx_vector delta = {1.0f - gain + gain * dot, gain * cross};
    struct rx_vector next = phase_product(state->advance, delta);
    state->advance = phase_unit(next.x, next.y);
    state->phase = phase_unit(0.52f * pred.x + 0.48f * obs.x, 0.52f * pred.y + 0.48f * obs.y);
    state->lock = 0.72f * state->lock + 0.28f * dot;
    return k;
}
#endif


#if RX_PHASE_RETRY
/* Local centering only on the final retry, after burst weighting.
 * The original ring and the other candidate clocks remain untouched. */
static RX_APP_CODE const int8_t *center_symbol(const int8_t *samples)
{
    int8_t *dst = spectral_work.clock_corrected;
    for (unsigned h = 0; h < 2u; ++h) {
        int sum = 0;
        for (unsigned i = h; i < 2u * RX_N; i += 2u)
            sum += samples[i];
        int mean = (sum + (int)RX_N / 2) >> RX_SF;
        for (unsigned i = h; i < 2u * RX_N; i += 2u) {
            int a = samples[i] - mean;
            dst[i] = (int8_t)(a > 126 ? 126 : a < -126 ? -126 : a);
        }
    }
    return dst;
}

/* Remove a drifting carrier leak before suppressing impulsive blocks.
 * Seed each I/Q mean from the first symbol and follow it with a 1/32
 * update per chip. The accumulator fits in signed Q5 for any CS8 input.
 * clock_window may already have written the input to the same scratch. */
static RX_APP_CODE const int8_t *track_dc(const int8_t *samples)
{
    int8_t *dst = spectral_work.clock_corrected;
    for (unsigned h = 0; h < 2; ++h) {
        int mean = 0;
        if (rx->sym_i) {
            mean = rx->dc_q5[h];
        } else {
            for (unsigned i = h; i < 2u * RX_N; i += 2u)
                mean += samples[i];
            mean = mean * 32 / (int)RX_N;
        }
        for (unsigned i = h; i < 2u * RX_N; i += 2u) {
            int v = samples[i] - ((mean + 16) >> 5);
            mean += v;
            dst[i] = (int8_t)(v > 126 ? 126 : v < -126 ? -126 : v);
        }
        rx->dc_q5[h] = mean;
    }
    return dst;
}

/* A wrong SFD bin can still decode a CRC frame with a large frequency
 * error. Check the same bin on the other downchirp in a separate pump
 * step. Never start a retry with an old window or queued search work. */
static RX_APP_CODE int phase_check_step(void)
{
    if (!spectral_work.probe_count && ring_holds(rx->other_sfd) &&
        (int32_t)(dm.write_abs - (rx->other_sfd + RX_N)) >= 0) {
        window_near(dm.ring[rx->sfd_phase], rx->other_sfd, RX_UP, NULL, NULL, rx->sfd_bin);
        float noise = lora_median_power(mag, RX_N) + 1e-12f;
        float power = mag[rx->sfd_bin];
        if (power >= 3.0f * noise) {
            /* At low SNR the wrong SFD branch can still pass CRC.
             * Require the exact bin on the other chirp to clear both
             * the noise floor and the strongest competing peak. */
            if (rx->stage == P_DC_CHECK) {
                float peak = 0.0f;
                for (unsigned i = 0; i < RX_N; ++i)
                    if (mag[i] > peak) peak = mag[i];
                rx->aligned_retry_ok = power >= 5.0f * noise && power >= 0.6f * peak;
            }
            rx->cand = rx->stage == P_DC_CHECK ? DC_RETRY : PHASE_RETRY;
            restart_symbols();
            return 1;
        }
    }
    detection_failed();
    return 1;
}
#endif

/* One payload symbol; 0 while its window is not in the ring yet. */
static RX_APP_CODE int symbol_step(void)
{
    unsigned cwl = rx->first ? 8u : 4u + rx->cr;
    struct symbol_window w = symbol_window();
    if (!symbol_window_ready(w))
        return 0;
    if (!ring_holds(w.oldest)) {
        /* The current retry cannot complete, but an earlier candidate may
         * already have read the entire frame. A validated header claiming
         * a CRC always takes precedence over an unchecked payload. */
        if (rx->saved_kind == SAVE_REPAIRED ||
            (rx->saved_kind == SAVE_NO_CRC && !rx->saw_crc_header)) {
            TRACE("lora: keeping completed candidate after ring overwrite\n");
            commit_result(&rx->saved_frame, rx->saved_end);
        } else {
            frame_lost();
        }
        return 1;
    }
#if SPECTRAL_PHASE
    float correction = w.use_clock ? rx->clock_up * ((float)rx->sym_i + rx->clock_ref) +
                                     rx->tone_adjust + (float)w.position / 2048.0f : 0.0f;
    if (fabsf(correction - rx->clock_rot) >= 0.0625f) {
        /* Give the live capture pump a chance to service a bank switch
         * between rebuilding the rotation and executing the payload FFT. */
        rx->clock_rot = correction;
        rot_build(rx->lam + correction);
        return 1;
    }
    const int8_t *samples = clock_window(w.at, w.phase, w.fraction);
#if LORA_RX_IMPULSE
    int alternate = rx->cand == 1u || rx->fixed_clock;
#if LORA_RX_SHORT_TRACK
    alternate |= !rx->cand && rx->short_retry;
#endif
#if LORA_RX_COHERENT
    alternate |= current_erasures()->coherent;
#endif
    /* Once a CRC header is known, preserve its timing alternatives. */
    int retry_header = rx->first && rx->cand == 1u && dm.require_crc &&
                       !rx->saw_crc_header && !rx->fixed_clock;
#if RX_PHASE_RETRY
    if (rx->cand >= TRACK_DC_RETRY)
        samples = weight_impulses(track_dc(samples), &rx->impulse_floor);
    else if (rx->cand == DC_RETRY)
        samples = center_symbol(weight_impulses(samples, &rx->impulse_floor));
    else
#endif
    if (retry_header || (alternate && !rx->first && rx->has_crc))
        samples = weight_impulses(samples, &rx->impulse_floor);
#endif
    unsigned k;
#if LORA_RX_COHERENT
    if (current_erasures()->coherent) {
        /* phase_bins aliases the seam buffers. Keep samples valid for
         * the subsequent clock update even when the ring wrapped. */
        if (samples == win_gather) {
            memcpy(spectral_work.clock_corrected, samples, 2u * RX_N);
            samples = spectral_work.clock_corrected;
        }
        k = phase_window(samples, w);
    } else
#endif
        k = window_samples(samples, RX_DOWN, rx->rot, NULL, RX_N, NULL);
    int track = rx->plen >= 24u;
#if LORA_RX_SHORT_TRACK
    track |= rx->short_retry && !rx->cand;
#endif
    if (w.use_clock && !rx->first && track) {
        if (!(rx->sym_i & 1u))
            track_payload_clock(samples, k, correction);
        rx->timing_adjust += rx->timing_rate;
        rx->tone_adjust += rx->tone_rate;
    }
#else
    unsigned k = window(dm.ring[w.phase], w.at, RX_DOWN, rx->rot);
#endif
#if LORA_RX_SOFT_FEC
    int soft_header = rx->first && dm.require_crc && rx->fec_sync_ok && !rx->saw_crc_header && rx->cand == 1u;
    if (soft_header)
        k = measure_header(rx->collected);
#endif
    /* A CRC-valid candidate needs no score. Only rank frames with no CRC. */
    if ((!dm.require_crc && (rx->first || !rx->has_crc))
#if LORA_SPECTRAL_RX
        || (rx->first && rx->cand <= 1u)
#endif
    )
        rx->cand_score += peak_ratio(k);
#if LORA_SYNC_BERNIER
    /* the carrier offset, integer part included, is off the value */
    int s = (int)RX_BIN(k - rx->symoff);
#elif LORA_SYMBOL_ARGMAX
    int s = (int)k;
#else
    float pos = lora_peak_position(mag, k, RX_N);
    int s = (int)lora_lrintf(pos) % RX_N;
    if (s < 0)
        s += RX_N;
#endif
#if LORA_SOFT_CR1
#if LORA_RX_COHERENT
    if (use_column())
        column_peaks(rx->collected);
    else
#endif
    if (!rx->first && rx->cr == 1u && rx->has_crc) {
#if LORA_CR1_ERASURES
        if (can_record_erasure())
            measure_cr1_symbol(rx->collected, mag[k]);
#endif
        unsigned gray = RX_BIN((unsigned)s - 1u);
        gray ^= gray >> 1;
        const float inv_peak = 1.0f / (mag[k] + 1e-12f);
        for (int delta = -1; delta <= 1; delta += 2) {
            unsigned other = RX_BIN(s + delta - 1);
            other ^= other >> 1;
            /* Adjacent bins differ by one Gray bit. Follow that bit
             * through the diagonal deinterleaver into its parity row. */
            unsigned bit = (unsigned)__builtin_ctz(gray ^ other);
            unsigned row = (rx->collected + bit) % RX_SF;
            unsigned bin = RX_BIN((int)k + delta);
            float ratio = mag[bin] * inv_peak;
            if (ratio > rx->soft_ratio[row]) {
                rx->soft_ratio[row] = ratio;
                rx->soft_bit[row] = 1u << (cwl - 1u - rx->collected);
            }
        }
    }
#endif
#if LORA_RX_SOFT_FEC
    if (!use_column() && !rx->first && rx->cr > 1u && rx->has_crc && rx->fec_sync_ok &&
        current_erasures()->corrected_bits <= LORA_RX_FEC_BITS)
        measure_fec_symbol(rx->collected, k);
#endif
    rx->syms_acc[rx->collected++] = (unsigned)s;
    rx->sym_i++;
    if (rx->collected < cwl)
        return 1;

    /* block complete: Gray descramble, diagonal deinterleave, Hamming */
    unsigned rows = rx->first ? LORA_HEADER_ROWS(RX_SF) : RX_SF;
    unsigned acc[8] = { 0, 0, 0, 0, 0, 0, 0, 0 };
    for (unsigned i = 0; i < cwl; i++) {
        unsigned g = RX_BIN(rx->syms_acc[i] - 1u);
        g ^= g >> 1;
        for (unsigned j = 0; j < rows; j++) {
            unsigned bit = (g >> (RX_SF - 1u - j)) & 1u;
            unsigned r = (i + rows - 1u - j) % rows;
            acc[r] = (acc[r] << 1) | bit;
        }
    }
#if LORA_SOFT_CR1
#if LORA_RX_COHERENT
    if (use_column())
        repair_column(acc);
    else
#endif
    if (!rx->first && rx->cr == 1u && rx->has_crc) {
#if LORA_CR1_ERASURES
        struct rx_erasures *state = current_erasures();
        unsigned erased = 0;
#if LORA_RX_WEAK_CR1
        unsigned weak = 0;
#endif
        uint32_t delta = 0;
        /* A broadband burst raises the total power without putting most of
         * it in one bin. In a five-symbol block require a 6 dB excess over
         * the mean of the other four, and a peak below one sixth of total. */
        if (can_record_erasure() && state->loudest > state->total - state->loudest &&
            6.0f * state->peak < state->loudest)
            erased = 1u << (cwl - 1u - state->symbol);
#if LORA_RX_WEAK_CR1
        /* Do not change the two bytes XORed into the CRC, or the CRC
         * itself. Leave the original burst hypothesis in priority. */
        else if (can_record_erasure() && !state->count && state->weak_count < RX_ERASURE_PATCHES &&
                 rx->nib_len + RX_SF <= 1u + 2u * rx->plen &&
                 RX_N * state->weakest_peak < 10.0f * state->weakest_energy) {
            unsigned pos = state->weakest;
            unsigned syndrome = 0;
            for (unsigned j = 0; j < rows; ++j)
                syndrome |= (unsigned)__builtin_parity(acc[j]) << j;
            unsigned cost = 256;
            for (unsigned j = 0; j < 5; ++j)
                for (unsigned k = 0; k < 3; ++k)
                    if (state->flip[j][k] == syndrome && state->loss[j][k] < cost) {
                        pos = j;
                        cost = state->loss[j][k];
                    }
            erased = 1u << (cwl - 1u - pos);
            weak = 1;
        }
#endif
#endif
        for (unsigned j = 0; j < rows; j++) {
            unsigned parity = acc[j] ^ (acc[j] >> 4);
            parity ^= parity >> 2;
            parity ^= parity >> 1;
            if (parity & 1u) {
                acc[j] ^= rx->soft_bit[j];
#if LORA_CR1_ERASURES
                /* The last two payload bytes enter the wire CRC by XOR.
                 * Require them and the CRC bytes to agree with the hard
                 * decisions before using this CRC to validate a repair. */
                if (rx->nib_len + j >= 1u + 2u * rx->plen &&
                    lora_hamming_decode(rx->soft_bit[j], 1u))
                    state->tail_unconfirmed = 1u;
#if LORA_RX_WEAK_CR1
                unsigned row = rx->nib_len + j;
                unsigned first = 1u + 2u * rx->plen;
                if (row >= first && row - first < 8u)
                    state->tail_syndrome |= 1u << (row - first);
#endif
                if (erased)
                    delta |= (uint32_t)lora_hamming_decode(erased ^ rx->soft_bit[j], 1u) << (4u * j);
#endif
            }
        }
#if LORA_CR1_ERASURES
        if (delta) {
            struct rx_erasure_patch patch = { delta, (uint16_t)rx->nib_len };
#if LORA_RX_WEAK_CR1
            if (weak)
                state->weak[state->weak_count++] = patch;
            else
#endif
                state->patches[state->count++] = patch;
        }
#endif
    }
    memset(rx->soft_ratio, 0, sizeof(rx->soft_ratio));
    memset(rx->soft_bit, 0, sizeof(rx->soft_bit));
#endif
    for (unsigned j = 0; j < rows; j++) {
        unsigned nib = lora_hamming_decode(acc[j], rx->first ? 4u : rx->cr);
#if LORA_RX_SOFT_FEC
        if (soft_header && fec_word(nib, 4u) != acc[j])
            nib = soft_word(acc[j], nib, 4u, current_erasures()->reliability[j]);
#endif
        rx->nib[rx->nib_len++] = (uint8_t)nib;
    }
#if LORA_RX_SOFT_FEC
    if (!use_column() && !rx->first && rx->cr > 1u && rx->has_crc && rx->fec_sync_ok &&
        current_erasures()->corrected_bits <= LORA_RX_FEC_BITS)
        record_fec_block(acc, rx->nib_len - rows);
#endif
    rx->collected = 0;
    if (rx->first) {
        rx->plen = (unsigned)((rx->nib[0] << 4) | rx->nib[1]);
        rx->cr = LORA_CR_OF_NIB2(rx->nib[2]);
        rx->has_crc = rx->nib[2] & 1u;
        rx->header_score = rx->cand_score;
        unsigned require_crc = dm.require_crc;
#if LORA_SPECTRAL_RX
        require_crc |= rx->weak_downchirp;
#if SPECTRAL_PHASE
        require_crc |= rx->fixed_clock;
#endif
#endif
        if (rx->cr < 1u || rx->cr > 4u || rx->plen == 0u ||
            (require_crc && !rx->has_crc)) {
            candidate_fail();
            return 1;
        }
#if !LORA_NO_HEADER_ABORT
        /* the header parities are independent redundancy: a candidate that
         * fails them can never be accepted, so spare its payload windows */
        unsigned h4, h5;
        lora_header_check(rx->nib, &h4, &h5);
        if ((unsigned)rx->nib[3] != h4 || (unsigned)rx->nib[4] != h5) {
            candidate_fail();
            return 1;
        }
        rx->saw_crc_header |= rx->has_crc;
#endif
        TRACE("  header at candidate %u: len %u, cr %u, crc %u, score %.2f\n",
              rx->cand, rx->plen, rx->cr, rx->has_crc, rx->header_score);
        rx->need = 5u + 2u * rx->plen + (rx->has_crc ? 4u : 0u);
        unsigned symbols = 8u + (4u + rx->cr) * ((rx->need - rows + RX_SF - 1u) / RX_SF);
        /* A weaker no-CRC header cannot displace a completed frame by
         * claiming symbols beyond its end. CRC candidates keep priority. */
        if (!rx->has_crc && rx->saved_kind == SAVE_NO_CRC && symbols > rx->best_no_crc_symbols &&
            rx->header_score <= rx->best_no_crc_header_score) {
            candidate_fail();
            return 1;
        }
#if LORA_SPECTRAL_RX
        /* Full-frame retry is impossible once the header has left the ring.
         * Compare the two sampling phases while their headers are available. */
        unsigned header = (rx->plen << 4) | (rx->cr << 1) | rx->has_crc;
        if (rx->phase_probe == PHASE_PROBE_OTHER) {
            /* A corrupted length can keep both slots busy past the next
             * preamble. Allow a shorter, stronger second header when
             * both phases agree on CR and require a payload CRC. */
            int shorter = LORA_RX_PHASE_LENGTH && rx->has_crc &&
                          (header & 15u) == (rx->phase_probe_header & 15u) &&
                          header < rx->phase_probe_header && rx->header_score >= 64.0f;
            if ((!shorter && header != rx->phase_probe_header) ||
                rx->header_score < rx->phase_probe_score * 1.05f) {
                rx->phase_probe = PHASE_PROBE_DONE;
                rx->cand = 0;
                restart_symbols();
                return 1;
            }
            rx->phase_probe = PHASE_PROBE_DONE;
        } else if (rx->phase_probe == PHASE_PROBE_IDLE && rx->cand == 0u &&
                   (symbols + 8u) * RX_N >= RX_HISTORY_CHIPS) {
            rx->phase_probe = PHASE_PROBE_OTHER;
            rx->phase_probe_header = header;
            rx->phase_probe_score = rx->header_score;
            rx->cand = 1u;
            restart_symbols();
            return 1;
        }
#endif
#if RX_PHASE_RETRY
        /* Preserve an earlier checked header. A first header found only
         * after centering must fit within the replay history. */
        if (rx->cand >= PHASE_RETRY &&
            (rx->phase_probe_header ? header != rx->phase_probe_header :
                                      (symbols + 8u) * RX_N >= RX_HISTORY_CHIPS)) {
            detection_failed();
            return 1;
        }
        rx->phase_probe_header = header;
#endif
        rx->first = 0;
#if SPECTRAL_PHASE
        if (rx->clock_tracking && !rx->clock_high_confidence && rx->has_crc && rx->plen >= 24u) {
            /* Keep the rotation used for the validated header. An uncertain
             * preamble fit contributes a rate from the first data symbol. */
            float index = (float)rx->sym_i;
            rx->tone_adjust = -rx->clock_up * (index + rx->clock_ref) - rx->clock_delay * index;
        }
        reserve_fixed_clock();
#endif
    } else {
#if SPECTRAL_PHASE
        if (rx->sym_i <= 24u)
            reserve_fixed_clock();
#endif
        if (rx->nib_len >= rx->need)
            pending_finish();
    }
    return 1;
}

#if LORA_SPECTRAL_RX
/* Weight sync evidence on the decoder core, independently of the payload.
 * Normally keep downchirps intact: near the passband edge their envelope
 * varies with frequency, which would bias timing and carrier estimates. */
static RX_APP_CODE unsigned sync_window(const int8_t *ring, uint32_t at, const rx_coeff_t *ref,
                                        const rx_coeff_t *rot, float *off, unsigned hint)
{
#if LORA_RX_IMPULSE
    const int8_t *samples = history_samples(ring, at, RX_N, win_gather);
    if (dm.require_crc)
        samples = weight_impulses(samples, NULL);
#if RX_PAIR_RETRY
    if (DEFERRED_PAIR)
        samples = center_symbol(samples);
#endif
    return window_samples(samples, ref, rot, off, hint, NULL);
#else
    return window_near(ring, at, ref, rot, off, hint);
#endif
}

/* Reference the quiet preamble when a burst lifts the current floor.
 * Cap the correction at 3 dB to keep an isolated quiet window from
 * letting unrelated noise peaks through the timing gates. */
static float preamble_noise_floor(float median)
{
    if (rx->preamble_noise == 0.0f || median < rx->preamble_noise)
        rx->preamble_noise = median;
    return rx->preamble_noise > 0.5f * median ? rx->preamble_noise : 0.5f * median;
}

#if LORA_RX_SYNC_TAIL
/* SF6 has two additional upchirps starting 4.25 symbols after the
 * first sync nibble. Test one per pump step on the preamble grid.
 * A negative result resumes the unmodified coarse search. */
static RX_APP_CODE int confirm_sf6_sync(void)
{
    uint32_t at = rx->sync_scan + 2u * RX_N + RX_N / 4u + (rx->probe_sync.step - 1u) * RX_N;
    if ((int32_t)(dm.write_abs - at) < (int32_t)RX_N)
        return 0;
    if (!ring_holds(at)) {
        frame_lost();
        return 1;
    }
    unsigned k = sync_window(dm.ring[0], at, RX_DOWN, NULL, NULL, 0);
    float ratio = mag[k] / (lora_median_power(mag, RX_N) + 1e-12f);
    if (rx->probe_sync.step == 1u && ratio >= 3.0f) {
        rx->probe_sync.first = ratio;
        rx->probe_sync.step = 2u;
        return 1;
    }
    /* An isolated strong upchirp can be the start of the pair one
     * symbol late. Require both trailing chirps within 9 dB. */
    if (rx->probe_sync.step == 2u && ratio >= 3.0f && ratio + rx->probe_sync.first >= 20.0f &&
        ratio <= 8.0f * rx->probe_sync.first && rx->probe_sync.first <= 8.0f * ratio) {
        rx->probe_sync.confirmed = 1;
        rx->t_app = rx->sync_scan - 2u * RX_N;
        rx->stage = P_SCANBACK;
    }
    rx->probe_sync.step = 0;
    return 1;
}
#endif


/* Search for the configured sync word on the grid of this preamble line.
 * Once both symbols match, go back over the contiguous upchirps. The
 * distance to the SFD depends only on what was visible in this capture. */
static RX_APP_CODE int find_sync_step(void)
{
#if LORA_RX_SYNC_TAIL
    if (rx->probe_sync.step)
        return confirm_sf6_sync();
#endif
    uint32_t start = rx->sync_scan;
    if ((int32_t)(dm.write_abs - start) < (int32_t)RX_N)
        return 0;
    if (!ring_holds(start)) {
        frame_lost();
        return 1;
    }
    if ((int32_t)(start - rx->t_app0) >= (int32_t)(255u * RX_N)) {
        detection_failed();
        return 1;
    }
    sync_window(dm.ring[0], start, RX_DOWN, NULL, NULL, RX_N);
    unsigned hint = preamble_hint(start);
    const float median = lora_median_power(mag, RX_N) + 1e-12f;
    preamble_noise_floor(median);
    unsigned symbols[] = { (RX_DSP.sync_word & 0xF0u) >> 1, (RX_DSP.sync_word & 0x0Fu) << 3 };
    float powers[3] = { 0.0f };
    unsigned preamble_bin = hint;
    for (unsigned j = 0; j < 3u; j++) {
        unsigned bin = j == 0u ? hint : hint + symbols[j - 1u];
        for (unsigned d = RX_N - 2u; d <= RX_N + 2u; d++) {
            float power = mag[RX_BIN(bin + d)];
            if (power > powers[j]) {
                powers[j] = power;
                if (!j)
                    preamble_bin = RX_BIN(bin + d);
            }
        }
    }
    /* The longest transform has enough processing gain for the original
     * timing search. Avoid changing its carrier estimate on weak locks. */
    const int weak_search = LORA_RX_JOINT_SYNC && dm.require_crc && RX_SF < 8;
    const float search = weak_search ? (RX_SF == 6 && !LORA_RX_REFINE_SYNC ? 5.0f : 4.0f) : SPECTRAL_SYNC_SEARCH_POWER;
    if (rx->observed && rx->sync_previous && powers[2] >= search * median &&
        (!symbols[1] || powers[2] > powers[0])) {
        rx->t_app = start - RX_N;
        rx->stage = P_SCANBACK;
        return 1;
    }
#if LORA_RX_SYNC_TAIL
    if ((RX_SF == 6 || RX_PAIR_RETRY) && dm.require_crc && symbols[0] && symbols[1]) {
        float second = powers[2] / median;
        float line = powers[0] / median;
        float sum = rx->probe_sync.sync + second;
#if RX_PAIR_RETRY
        /* Save the strongest pair above the competing preamble line.
         * A single strong tone can mask its neighbour. Do not divert
         * the search until it would otherwise abandon the train. */
        float score = sum - rx->probe_sync.line - line;
        if (rx->observed >= 5u && rx->quiet && rx->probe_sync.sync >= 1.2f &&
            second >= 1.2f && sum >= 8.0f && score > rx->probe_sync.pair_score &&
            (rx->probe_sync.sync >= search || second >= search)) {
            rx->probe_sync.pair_score = score;
            rx->probe_sync.pair_start = start - RX_N;
        }
#endif
        /* If this looks like the first sync nibble, allow the normal
         * detector to see its successor before committing to a pair. */
        if (RX_SF == 6 && rx->observed >= 2u && rx->probe_sync.sync >= 1.3f && second >= 1.3f &&
            sum >= 8.0f && sum > rx->probe_sync.line + line &&
            (powers[1] < search * median || powers[1] <= powers[2]))
            rx->probe_sync.step = 1;
        rx->probe_sync.sync = powers[1] / median;
        rx->probe_sync.line = line;
    }
#endif
    rx->sync_previous = powers[1] >= search * median && (!symbols[0] || powers[1] > powers[0]);
    float observe = weak_search ? 10.0f : 16.0f;
    if (weak_search && RX_SF == 6)
        observe = LORA_RX_REFINE_SYNC ? 8.0f : 12.0f;
    if (powers[0] >= observe * median && (!symbols[0] || !rx->sync_previous)) {
        if (!rx->observed)
            rx->observed_start = start;
        rx->observed++;
        rx->quiet = 0;
        /* A very long train can drift through more than one bin. Move the
         * scan grid when the tracked peak reaches the edge of its search. */
        if (powers[0] >= 36.0f * median) {
            int bin = (int)RX_BIN(preamble_bin + RX_N / 2u) - (int)(RX_N / 2u);
            if (bin > 2 || bin < -2) {
                rx->sync_scan -= (uint32_t)bin;
                rx->acquisition_bin = RX_BIN(preamble_bin - start);
            }
        }
    } else if (++rx->quiet > SPECTRAL_DEPTH + 1u) {
#if RX_PAIR_RETRY
        if (!spectral_work.probe_count && rx->probe_sync.pair_score > 0.0f &&
            ring_holds(rx->probe_sync.pair_start - 2u * RX_N)) {
            rx->t_app = rx->probe_sync.pair_start;
            rx->probe_sync.deferred = PAIR_AFTER_SEARCH;
            rx->stage = P_SCANBACK;
            return 1;
        }
#endif
        detection_failed();
    }
    rx->sync_scan += RX_N;
    return 1;
}
#endif

/* Walk back over whole preamble symbols while the dechirped peak stays. */
static RX_APP_CODE int scanback_step(void)
{
    if (!ring_holds(rx->t_app)) {
        frame_lost();
        return 1;
    }
#if LORA_SPECTRAL_RX
    uint32_t w = rx->t_app - RX_N;
    if (rx->lead == CLOCK_CHIRPS || (int32_t)(w - spectral_work.history_start) < 0 || !ring_holds(w)) {
        rx->stage = P_AFTER_SCAN;
        return 1;
    }
#if LORA_RX_IMPULSE
    /* Use impulse suppression to recover the minimum pair only. Once
     * the expected preamble is complete, an impulsive boundary can be
     * the preceding frame. Never extend the clock fit across it. */
    if (dm.require_crc && rx->lead >= dm.preamble) {
        const int8_t *p = history_samples(dm.ring[0], w, RX_N, win_gather);
        if (weight_impulses(p, NULL) != p) {
            rx->stage = P_AFTER_SCAN;
            return 1;
        }
    }
#endif
    unsigned k = rx->lead < 2u ? sync_window(dm.ring[0], w, RX_DOWN, 0, 0, preamble_hint(w)) :
                                window_near(dm.ring[0], w, RX_DOWN, 0, 0, preamble_hint(w));
    float noise = preamble_noise_floor(lora_median_power(mag, RX_N) + 1e-12f);
    float required = LORA_RX_JOINT_SYNC && dm.require_crc && RX_SF < 8 && rx->lead < 3u ?
                     (LORA_RX_REFINE_SYNC && RX_SF == 6 ? 4.0f : 5.0f) : SPECTRAL_SCANBACK_POWER;
#if LORA_RX_JOINT_SYNC
    /* A burst can hide the end of a train that was already observed
     * further back. Bridge only the two windows needed for timing.
     * The sync word, header and mandatory payload CRC still have to pass. */
    if (dm.require_crc && RX_SF >= 7 && rx->observed >= 3u && rx->lead < 2u &&
        mag[k] <= required * noise) {
        rx->bridged = 1u;
        required = 3.0f;
    }
#endif
    if (mag[k] > required * noise) {
        rx->t_app = w;
        rx->lead++;
        if ((int32_t)(w - rx->observed_start) < 0)
            rx->observed_start = w;
    } else if (rx->lead >= 2u) {
        rx->stage = P_AFTER_SCAN;
    } else {
        detection_failed();
    }
#else
    if (rx->t_app < RX_N) {
        rx->stage = P_AFTER_SCAN;
        return 1;
    }
    unsigned w = rx->t_app - RX_N;
    unsigned k = window(dm.ring[0], w, RX_DOWN, 0);
    if (peak_ratio(k) > 6.0f) {
        rx->t_app = w;
        if (rx->t_app0 - rx->t_app > SCANBACK_MAX * RX_N)
            detection_failed(); /* runaway: not a frame */
    } else {
        rx->stage = P_AFTER_SCAN;
    }
#endif
    return 1;
}

#if LORA_SYNC_BERNIER
static void grid_place(void);
#endif

#if LORA_RX_COHERENT && LORA_RX_JOINT_SYNC
/* Only after both individual SFD tests have failed. The phase advance
 * measured on the upchirps also applies to the repeated downchirps.
 * Without a reliable phase, add powers. The aligned FFT below still
 * measures the offset independently on the second downchirp. */
static RX_APP_CODE unsigned sfd_pair_peak(void)
{
    float c = 0.0f, s = 0.0f;
    if (rx->phase_cfo_known)
        lora_cossin(-2.0f * (float)M_PI * rx->phase_cfo, &c, &s);
    unsigned peak = 0;
    for (unsigned i = 0; i < RX_N; i++) {
        float a = rx->rot[2u * i], b = rx->rot[2u * i + 1u];
        float x = spectral_work.phase_bins[2u * i], y = spectral_work.phase_bins[2u * i + 1u];
        mag[i] = a * a + b * b + mag[i] + 2.0f * (a * (x * c - y * s) + b * (x * s + y * c));
        if (mag[i] > mag[peak])
            peak = i;
    }
    float noise = lora_median_power(mag, RX_N) + 1e-12f;
    return mag[peak] >= 6.0f * noise ? peak : RX_N;
}
#endif

#if RX_OUTER_BAND
/* An up/down FFT pair locates the carrier modulo half a bandwidth.
 * A half-band ambiguity moves the predicted chirp wrap by half a
 * symbol. The half-chip cross product then changes sign on one side
 * of the wrap. A whole bandwidth flips both signs. Use two projections
 * a quarter turn apart, retaining the chip-rate FFT convention. */
static RX_APP_CODE void resolve_half_chips(void)
{
    int real[2] = {0}, imag[2] = {0};
    int delay = lora_lrintf(rx->fc - rx->tone);
    unsigned at = rx->t_grid + RX_N + RX_BIN(delay);
    for (unsigned j = 0; j < (rx->lead > 3u ? 2u : 1u); ++j, at += RX_N) {
        const int8_t *a = history_samples(dm.ring[0], at, RX_N, spectral_work.clock_seam[0]);
        const int8_t *b = history_samples(dm.ring[1], at, RX_N, spectral_work.clock_seam[1]);
        for (unsigned half = 0; half < 2u; ++half) {
            for (unsigned i = half * RX_N; i < (half + 1u) * RX_N; i += 2u) {
                real[half] += a[i] * b[i] + a[i + 1] * b[i + 1];
                imag[half] += a[i] * b[i + 1] - a[i + 1] * b[i];
            }
        }
    }
    float co, si;
    lora_cossin((float)M_PI * (rx->fc / RX_N - 0.25f), &co, &si);
    float first = real[0] * co + imag[0] * si;
    float second = imag[1] * co - real[1] * si;
    rx->opposite_phase = rx->fc >= 0.0f ? first < 0 : second < 0;
    if ((first < 0) != (second < 0))
        rx->fc += rx->fc < 0 ? RX_N * 0.5f : -0.5f * RX_N;
    rx->u = lora_wrapf(rx->fc - rx->tone, (float)RX_N);
}

/* Coarse sync search can lock one symbol early or late near BW/2.
 * Compare the first sync tone on the two adjacent candidate grids.
 * A cyclic shift of the conjugate chirp supplies the integer-bin
 * reference. No new FFT or additional acquisition buffer is needed. */
static RX_APP_CODE void verify_sync_position(void)
{
    int step = rx->u > 0 ? -(int)RX_N : (int)RX_N;
    uint32_t start = rx->t_app + rx->lead * RX_N;
    unsigned bin = RX_BIN((int)lora_lrintf(rx->tone + rx->a + rx->s + 0.5f * rx->phase_first) +
                          ((RX_DSP.sync_word & 240u) >> 1));
    float score[2] = {0};
    for (unsigned j = 0; j < 2; ++j) {
        uint32_t at = start + j * (uint32_t)step;
        if (!ring_holds(at) || (int32_t)(dm.write_abs - at) < (int)RX_N)
            break;
        const int8_t *x = history_samples(dm.ring[rx->phase_first], at, RX_N, win_gather);
        int re = 0, im = 0;
        for (unsigned i = 0; i < RX_N; i += 2u) {
            int a = x[2u * i], b = x[2u * i + 1u];
            unsigned k = 2 * RX_BIN(i + bin);
            int c = RX_DSP.q_down[k], d = RX_DSP.q_down[k + 1u];
            re += a * c - b * d;
            im += b * c + a * d;
        }
        score[j] = (float)re * re + (float)im * im;
    }
    if (score[1] > 2.0f * score[0]) {
        rx->t_grid += (uint32_t)step;
        grid_place();
    }
}
#endif

/* The SFD: preamble + sync word symbols in, two down-chirps. The first must
 * dechirp to a peak with the up-chirp as reference. */
static RX_APP_CODE int sfd_step(void)
{
    unsigned sfd = rx->t_app + (packet_preamble() + 2u) * RX_N;
#if LORA_SPECTRAL_RX
    sfd += rx->sfd_symbol * RX_N;
#endif
    if ((int32_t)(dm.write_abs - (sfd + RX_N)) < 0)
        return 0;
    if (!ring_holds(sfd)) {
        frame_lost();
        return 1;
    }
#if LORA_SYNC_BERNIER
    float off;
#if LORA_RX_COHERENT && LORA_RX_JOINT_SYNC
    /* Rotation storage is private to the candidate and unused until
     * sync verification. The second spectrum aliases window_seam, so
     * gather across the ring boundary into a separate interpolation
     * buffer. The half-window frequency fit still needs its input. */
    int pair = RX_SF == 6 && dm.require_crc && rx->lead >= 2u && rx->snr_db < 0.0f;
    int16_t *bins = pair ? (rx->sfd_symbol ? spectral_work.phase_bins : rx->rot) : NULL;
    const int8_t *samples = history_samples(dm.ring[0], sfd, RX_N, spectral_work.clock_corrected);
#if LORA_RX_IMPULSE
    /* Only the recovered train uses impulse weighting on the SFD.
     * A burst here can move the carrier by tens of bins even when
     * the surviving upchirps suffice to decode the payload. */
#if RX_PAIR_RETRY
    if (DEFERRED_PAIR)
        samples = center_symbol(weight_impulses(samples, NULL));
    else
#endif
    if (rx->bridged)
        samples = weight_impulses(samples, NULL);
#endif
    unsigned k = window_samples(samples, RX_UP, NULL, &off, RX_N, bins);
    rx->sfd_phase = 0;
#else
    unsigned k = window_off(dm.ring[0], sfd, RX_UP, 0, &off);
#endif
#if LORA_SPECTRAL_RX
    float noise = preamble_noise_floor(lora_median_power(mag, RX_N) + 1e-12f);
    float required = rx->sfd_symbol ? SPECTRAL_SFD_RETRY_POWER : SPECTRAL_SFD_FIRST_POWER;
#if LORA_RX_JOINT_SYNC
    /* A weak retry needs support at the same bin on the first downchirp. */
    if ((RX_SF == 7 || (LORA_RX_REFINE_SYNC && RX_SF == 6)) && dm.require_crc &&
        rx->lead >= 3u && mag[k] < required * noise) {
        if (!rx->sfd_symbol)
            rx->sfd_bin = k;
        else if (RX_BIN(k + 1u - rx->sfd_bin) <= 2u)
            required = 6.0f;
    }
#endif
#if LORA_RX_SYNC_TAIL
    if (rx->probe_sync.confirmed)
        required = 8.0f;
#endif
#if RX_PAIR_RETRY && LORA_RX_JOINT_SYNC
    /* When a single downchirp led to an inconsistent sync word,
     * use both spectra even if either one passes its own threshold. */
    int joint = DEFERRED_PAIR == PAIR_AFTER_SYNC;
#else
    int joint = 0;
#endif
    if (joint || mag[k] < required * noise) {
        if (rx->sfd_symbol == 0u) {
            rx->sfd_symbol = 1u;
            return 1;
        }
#if LORA_RX_COHERENT && LORA_RX_JOINT_SYNC
        if (pair && (k = sfd_pair_peak()) < RX_N) {
            off = 0.0f;
            rx->sfd_phase = 2u; /* use the joint bin to guide realignment */
        } else
#endif
        {
            detection_failed();
            return 1;
        }
    }
#else
    float ratio = peak_ratio(k);
    if (ratio < 4.0f) {
        TRACE("lora: no SFD at chip %u (ratio %.1f)\n", sfd, ratio);
        detection_failed(); /* not our frame; the detector goes on */
        return 1;
    }
#endif
    /* T = f - u from the preamble, D = f + u here; each is known modulo a
     * bin, so u comes modulo 64 chips and f modulo 64 bins (half the
     * bandwidth): the branch nearest zero is taken first, the others are
     * candidates */
    float d = lora_wrapf((float)k + off, (float)RX_N);
    rx->u = 0.5f * lora_wrapf(d - rx->tone, (float)RX_N);
    rx->fc = lora_wrapf(0.5f * (d + rx->tone), RX_N / 2.0f);
#if SPECTRAL_PHASE && defined(LORA_RX_CFO_BRANCH)
    /* Keep the old narrow-band path and weak-signal thresholds. */
#if RX_OUTER_BAND
    rx->opposite_phase = 0;
#endif
    float branch_min = bandwidth_hz == NBLORA_BW_DEFAULT ? 0.12f : 0.185f;
    int edge = rx->snr_db >= 0.0f && fabsf(rx->fc) > RX_N * branch_min;
#if RX_OUTER_BAND
    int strong = bandwidth_hz == NBLORA_BW_DEFAULT && rx->snr_db >= 0.0f;
    if (strong && rx->lead >= 3u && ring_holds(rx->t_grid + RX_N)) {
        resolve_half_chips();
    } else
#endif
    if ((edge || (bandwidth_hz == NBLORA_BW_NARROW && fabsf(rx->fc) > RX_N * 0.10f)) &&
        rx->lead >= 3u && ring_holds(rx->t_grid + RX_N)) {
        int re = 0, im = 0;
        unsigned last = edge ? (rx->lead > 3u ? 3u : 2u) : 1u;
        for (unsigned j = 1; j <= last; j++) {
            unsigned at = rx->t_grid + j * RX_N;
            const int8_t *a = history_samples(dm.ring[0], at, RX_N, spectral_work.clock_seam[0]);
            const int8_t *b = history_samples(dm.ring[1], at, RX_N, spectral_work.clock_seam[1]);
            for (unsigned i = 0; i < 2u * RX_N; i += 2u) {
                re += a[i] * b[i] + a[i + 1] * b[i + 1];
                im += a[i] * b[i + 1] - a[i + 1] * b[i];
            }
        }
        int threshold = (re > 0 ? re : -re) / (edge ? 18 : 4);
        if ((rx->fc < 0 ? im : -im) > threshold) {
            float delta = rx->fc < 0 ? RX_N * 0.5f : -0.5f * RX_N;
            rx->u += delta;
            rx->fc += delta;
        }
        /* The separately wrapped timing and frequency must describe
         * the same branch of the measured preamble tone T = f - u. */
        if (edge)
            rx->u = lora_wrapf(rx->fc - rx->tone, (float)RX_N);
    }
#endif
    rx->cfo_hz = rx->fc * (LIVE_BW_HZ / RX_N);
    grid_place();
#if RX_OUTER_BAND
    if (strong && fabsf(rx->u) > 0.25f * RX_N)
        verify_sync_position();
#endif
    rx->stage = P_SFD2;
    TRACE("lora: sfd tone %.3f at chip %u: timing %.3f chips, carrier %+.0f Hz\n", d, sfd, rx->u, rx->cfo_hz);
#else
    unsigned k = window(dm.ring[0], sfd, RX_UP, 0);
    float ratio = peak_ratio(k);
    if (ratio < 4.0f) {
        TRACE("lora: no SFD at chip %u (ratio %.1f)\n", sfd, ratio);
        detection_failed(); /* not our frame; the detector goes on */
        return 1;
    }
    rx->cfo_hz = lora_wrapf(lora_peak_position(mag, k, RX_N), RX_N) / 2.0f * (LIVE_BW_HZ / RX_N);
    rx->stage = P_SYNC;
    rx->off = -3;
    rx->best_off = 0;
    rx->best_q = -1.0f;
#endif
    return 1;
}

#if LORA_SYNC_BERNIER
/* The grid moved onto the frame: round(u) chips, and the ring whose windows
 * lie within 0.25 chip of the symbols (ring 1's samples are half a chip
 * later than ring 0's, so its windows move back a chip when the frame starts
 * in the second half of a chip). */
static void grid_place(void)
{
    int a = lora_lrintf(rx->u);
    rx->a = (float)a;
    rx->e = rx->u - rx->a;
    rx->phase_first = fabsf(rx->e) > 0.25f;
    rx->s = rx->phase_first && rx->e < 0.0f ? -1 : 0;
    rx->t_frame = (uint32_t)((int32_t)rx->t_grid + a);
    rx->t_app = (uint32_t)((int32_t)rx->t_frame + rx->s);
}

static void symbols_start(void);

#if SPECTRAL_PHASE
/* Fit the slope of unwrapped phase observations at integer-spaced times. */
static float phase_slope(const float *phase, unsigned n, float *scatter)
{
    float center = 0.5f * (float)(n - 1u), mean = 0.0f, moment = 0.0f;
    for (unsigned i = 0; i < n; i++) {
        mean += phase[i];
        moment += ((float)i - center) * phase[i];
    }
    mean /= (float)n;
    float rate = moment * 12.0f / ((float)n * (float)(n * n - 1u));
    *scatter = 0.0f;
    for (unsigned i = 0; i < n; i++) {
        float error = phase[i] - mean - ((float)i - center) * rate;
        *scatter += error * error;
    }
    *scatter = sqrtf(*scatter / (float)(n - 2u));
    return rate;
}

/* The phase difference between the two halves follows the drift of the
 * dechirped tone. Phase acceleration at a fixed point follows the carrier.
 * Subtract the two rates to get the change of arrival time in chips/symbol. */
static RX_APP_CODE int clock_step_packet(void)
{
    unsigned i = rx->clock_index++;
    uint32_t start = rx->t_app + (i + 1u) * RX_N;
    if (!ring_holds(start)) {
        symbols_start();
        return 1;
    }
    const int8_t *samples = history_samples(dm.ring[rx->phase_first], start, RX_N, win_gather);
    for (unsigned half = 0; half < 2u; half++) {
        unsigned first = RX_N / 8u + half * (RX_N / 2u);
        int32_t re = 0, im = 0;
        for (unsigned j = first; j < first + RX_N / 4u; j++) {
            int32_t a = samples[2u * j], b = samples[2u * j + 1u];
            int32_t c = RX_ROT_Q15(rx)[2u * j], d = RX_ROT_Q15(rx)[2u * j + 1u];
            re += a * c - b * d;
            im += a * d + b * c;
        }
        rx->clock_phase[i][half] = atan2f((float)im, (float)re) / (2.0f * (float)M_PI);
    }
    unsigned n = rx->lead - 1u;
    if (i + 1u < n)
        return 1;

    float band[CLOCK_CHIRPS], previous[CLOCK_CHIRPS], advance[CLOCK_CHIRPS];
    for (unsigned j = 0; j < n; j++) {
        float first = rx->clock_phase[j][0], second = rx->clock_phase[j][1];
        float diff = lora_wrapf(second - first, 1.0f);
        previous[j] = first + 0.5f * diff;
        band[j] = j ? band[j - 1u] + lora_wrapf(diff - band[j - 1u], 1.0f) : diff;
        if (j) {
            float step = previous[j] - previous[j - 1u];
            advance[j - 1u] = j > 1u ? advance[j - 2u] + lora_wrapf(step - advance[j - 2u], 1.0f)
                                      : lora_wrapf(step, 1.0f);
        }
    }
    float band_noise, carrier_noise;
    float up = 2.0f * phase_slope(band, n, &band_noise);
    unsigned intervals = n - 1u;
    float carrier = phase_slope(advance, intervals, &carrier_noise);
    float carrier_error = carrier_noise * sqrtf(12.0f / ((float)intervals * (float)(intervals * intervals - 1u)));
    /* A poorly resolved acceleration does not invalidate the chirp-band fit. */
    if (fabsf(carrier) <= 1.5f * carrier_error || carrier_noise >= 0.035f)
        carrier = 0.0f;
    float delay = carrier - up;
    /* Avoid extrapolating noise as a drift on short/weak preambles. The
     * payload loop will still make corrections as clean symbols arrive. */
    float slope_error = 2.0f * band_noise * sqrtf(12.0f / ((float)n * (float)(n * n - 1u)));
    /* Limit a near-range fit to the tracking range. Discard gross outliers
     * and keep precise header correction within the original range. */
    if (fabsf(delay) <= 2.0f * CLOCK_RANGE && fabsf(carrier) <= 0.03f &&
        band_noise < 0.025f && fabsf(up) > 1.5f * slope_error) {
        /* Require a clean fit before changing unprotected bytes or the
         * initial header. CRC-protected payload can use the weaker prior. */
        rx->clock_high_confidence = fabsf(delay) <= CLOCK_RANGE && band_noise < 0.0015f && carrier_noise < 0.002f &&
                                    fabsf(up) > 3.0f * slope_error;
        float uncertainty = slope_error / up;
        float weight = rx->clock_high_confidence ? 1.0f : 1.0f - uncertainty * uncertainty;
        rx->clock_delay = clock_limit(delay * weight, CLOCK_RANGE);
        /* Keep the carrier acceleration unchanged by the timing clamp. */
        rx->clock_up = carrier * weight - rx->clock_delay;
        rx->clock_ref = (float)rx->lead + 4.25f - 0.5f * (float)(rx->lam_r - 1u);
    }
#if RX_OUTER_BAND
    /* Magnitude peaks can be biased by the missing end of a chirp.
     * On clean trains, the half-symbol phase difference measures the
     * residual up-tone and the inter-symbol phase its fractional carrier.
     * Reconstruct timing from their difference for this candidate only. */
    if (bandwidth_hz == NBLORA_BW_DEFAULT && rx->snr_db >= 0.0f &&
        (rx->opposite_phase || fabsf(rx->fc) > RX_N * 0.18f) &&
        band_noise < 0.015f && carrier_noise < 0.02f) {
        float tone_error = 2.0f * band[n / 2u] - up * (float)(n / 2u + 1u);
        float carrier_error_bins = lora_wrapf(advance[intervals / 2u] - rx->fc, 1.0f);
        float timing_error = carrier_error_bins - tone_error;
        if (fabsf(tone_error) < 0.85f && fabsf(timing_error) < 0.75f) {
            rx->tone += tone_error;
            rx->fc += carrier_error_bins;
            rx->u += timing_error;
            grid_place();
        }
    }
#endif
    TRACE("clock n=%u up=%+.5f carrier=%+.5f delay=%+.2f ppm (%.4f/%.4f) used=%d\n",
          n, up, carrier, delay * (1000000.0f / RX_N), band_noise, carrier_noise, rx->clock_up != 0.0f);
    symbols_start();
    return 1;
}
#endif

/* The SFD once more, on the realigned window of the chosen ring. The first
 * reading is taken wherever the detector's grid lies - with a carrier offset
 * that is f chips into the frame - and a window that runs past the first
 * down-chirp into the second reads its tone up to a bin off: the second
 * symbol sits in the decimated stream with a sign that depends on the sample
 * parity, half a chip away from the first. Within half a chip of the symbols
 * the window holds the one down-chirp, and u is good to a few hundredths. */
static RX_APP_CODE int sfd2_step(void)
{
    unsigned sfd = rx->t_app + (packet_preamble() + 2u) * RX_N;
#if LORA_SPECTRAL_RX
    sfd += rx->sfd_symbol * RX_N;
#endif
    if ((int32_t)(dm.write_abs - (sfd + RX_N)) < 0)
        return 0;
    if (!ring_holds(sfd)) {
        frame_lost();
        return 1;
    }
    float off;
    unsigned hint = RX_N;
#if LORA_RX_COHERENT && LORA_RX_JOINT_SYNC
    if (rx->sfd_phase == 2u)
        hint = RX_BIN((unsigned)lora_lrintf(rx->fc));
#endif
    unsigned k;
#if LORA_RX_COHERENT && LORA_RX_JOINT_SYNC && LORA_RX_IMPULSE
    if (rx->bridged || DEFERRED_PAIR)
        k = sync_window(dm.ring[rx->phase_first], sfd, RX_UP, NULL, &off, hint);
    else
#endif
        k = window_near(dm.ring[rx->phase_first], sfd, RX_UP, NULL, &off, hint);
#if LORA_SPECTRAL_RX
#if LORA_RX_SYNC_TAIL && LORA_RX_COHERENT
    /* Do not let a weak sync rescue promote an unrelated SFD peak. */
    if (RX_SF == 6 && dm.require_crc && rx->snr_db < 0.0f)
        rx->probe_sync.aligned_sfd = mag[k] >= 8.0f * (lora_median_power(mag, RX_N) + 1e-12f);
#endif
#if RX_PHASE_RETRY
    rx->other_sfd = rx->sfd_symbol ? sfd - RX_N : sfd + RX_N;
#endif
    rx->sfd_next = sfd + RX_N;
    rx->sfd_phase = rx->phase_first;
    rx->sfd_bin = k;
#endif
    float move = (float)((int32_t)rx->t_app - (int32_t)rx->t_grid) + 0.5f * (float)rx->phase_first;
    float d = lora_wrapf((float)k + off, (float)RX_N);
    float t = lora_wrapf(rx->tone + move, (float)RX_N); /* this ring's preamble tone here */
    rx->u = 0.5f * lora_wrapf(d - t, (float)RX_N) + move;
    rx->fc = lora_wrapf(0.5f * (d + t), RX_N / 2.0f);
#if SPECTRAL_PHASE && defined(LORA_RX_CFO_BRANCH)
    if (bandwidth_hz == NBLORA_BW_NARROW || (rx->snr_db >= 0.0f &&
        ((RX_OUTER_BAND && bandwidth_hz == NBLORA_BW_DEFAULT) || fabsf(rx->fc) > RX_N * 0.18f)))
        rx->fc += lora_lrintf((t - rx->fc) / (RX_N * 0.5f)) * (RX_N * 0.5f);
#endif
    rx->cfo_hz = rx->fc * (LIVE_BW_HZ / RX_N);
    grid_place();
    TRACE("lora: frame at chip %u (ring %u): timing %.3f chips, carrier %+.0f Hz, lam %.3f\n", rx->t_frame,
          rx->phase_first, rx->u, rx->cfo_hz, lora_wrapf(rx->tone + rx->a + 0.5f * (float)rx->phase_first, 1.0f));
#if LORA_SPECTRAL_RX
    rx->stage = P_SFD_VERIFY;
#else
    symbols_start();
#endif
    return 1;
}

#if LORA_SPECTRAL_RX
/* If either downchirp was unusable, require stronger sync peaks and a
 * valid payload CRC before publishing anything. */
static RX_APP_CODE int sfd_verify_step(void)
{
#if RX_PAIR_RETRY
    /* Check the other aligned downchirp even when acquisition used
     * the second one. A remote stronger peak indicates uncertain CFO. */
    if (DEFERRED_PAIR) {
        uint32_t start = rx->other_sfd;
        if ((int32_t)(dm.write_abs - (start + RX_N)) < 0)
            return 0;
        if (!ring_holds(start)) {
            frame_lost();
            return 1;
        }
        unsigned k = sync_window(dm.ring[rx->sfd_phase], start, RX_UP, NULL, NULL, rx->sfd_bin);
        float noise = lora_median_power(mag, RX_N) + 1e-12f;
        float peak = 0.0f;
        for (unsigned i = 0; i < RX_N; ++i)
            if (mag[i] > peak) peak = mag[i];
        /* A neighbouring peak is insufficient after choosing between
         * two carrier hypotheses. Short trains give a weaker time fit. */
        float exact = rx->lead < 4u ? 8.0f : 3.0f;
        if ((DEFERRED_PAIR == PAIR_AFTER_SYNC && mag[rx->sfd_bin] < exact * noise) ||
            mag[k] < 5.0f * noise || mag[k] < 0.6f * peak) {
            detection_failed();
            return 1;
        }
        rx->weak_downchirp = peak_ratio(k) < 4.0f;
    } else
#endif
    if (!rx->sfd_symbol) {
        uint32_t start = rx->sfd_next;
        if ((int32_t)(dm.write_abs - (start + RX_N)) < 0)
            return 0;
        if (!ring_holds(start)) {
            frame_lost();
            return 1;
        }
        unsigned k = window_near(dm.ring[rx->sfd_phase], start, RX_UP, 0, 0, rx->sfd_bin);
        rx->weak_downchirp = peak_ratio(k) < 4.0f;
    }
    rx->sync_index = 0;
    rx->sync_review = 0;
    rx->stage = P_SYNC_VERIFY;
    return 1;
}

#if LORA_RX_SYNC_TAIL && LORA_RX_COHERENT
enum { FOLD_CENTERED = 256u };

/* SF6 has eight distinct sync tones, all multiples of eight bins. Fold
 * the dechirped samples modulo eight. For tone 8*l the chirp wraps at
 * chip 64-8*l, so each successive tone moves one more block of eight
 * samples into the wrapped suffix. Its phase jump on the second sampling
 * grid has the opposite sign. One grid per pump, no change to the ring. */
static RX_APP_CODE void sync_fold(uint32_t start, float delay, unsigned half)
{
    unsigned tick = rx->phase_first + half;
    const int8_t *x = history_samples(dm.ring[tick & 1u], start + (tick >> 1), 64u, win_gather);
    if (rx->sync_review & FOLD_CENTERED)
        x = center_symbol(weight_impulses(x, NULL));
    int16_t *z = rx->rot;
    float tone = rx->fc - delay;
    rot_build(tone + 0.5f * (float)half);
    int32_t total[16] = {0}, tail[16] = {0}, energy = 0;
    for (unsigned j = 0; j < 128u; j += 2u) {
        int a = x[j], b = x[j + 1u], c = z[j], d = z[j + 1u];
        energy += a * a + b * b;
        z[j] = (int16_t)((a * c - b * d + 256) >> 9);
        z[j + 1u] = (int16_t)((a * d + b * c + 256) >> 9);
        total[j & 15u] += z[j];
        total[(j & 15u) + 1u] += z[j + 1u];
    }
    float jc, js, ac = 1.0f, as = 0.0f;
    lora_cossin(-2.0f * (float)M_PI * delay, &jc, &js);
    if (half) {
        jc = -jc;
        js = -js;
        /* Constant part of the extra half-chip chirp and carrier phase.
         * The tone-specific term exp(-i*pi*l/8) is applied below. */
        lora_cossin((float)M_PI * (0.5f - (tone + 0.25f) / 64.0f), &ac, &as);
    }
    for (unsigned l = 0; l < 8u; l++) {
        unsigned begin = 128u - 16u * l;
        if (l)
            for (unsigned i = 0; i < 16u; i++)
                tail[i] += z[begin + i];
        float re = 0.0f, im = 0.0f;
        for (unsigned i = 0; i < 8u; i++) {
            int tr = tail[2u * i], ti = tail[2u * i + 1u];
            if (!half && !i && l && delay > 0.0f) {
                tr -= z[begin];
                ti -= z[begin + 1u];
            }
            float a = (float)(total[2u * i] - tr) + jc * tr - js * ti;
            float b = (float)(total[2u * i + 1u] - ti) + jc * ti + js * tr;
            unsigned k = (i * l) & 7u;
            const int16_t *tw = RX_DSP.q_tw[8u * (k & 3u)];
            float sign = k < 4u ? 1.0f : -1.0f;
            re += sign * (a * tw[0] - b * tw[1]);
            im += sign * (a * tw[1] + b * tw[0]);
        }
        /* Undo Q6 samples and Q15 twiddles before combining the grids. */
        re *= 1.0f / 2097152.0f;
        im *= 1.0f / 2097152.0f;
        float *bin = rx->probe_sync.fold[l];
        if (!half) {
            bin[0] = re;
            bin[1] = im;
        } else {
            const int16_t *tw = RX_DSP.q_tw[4u * l];
            float c = (ac * tw[0] - as * tw[1]) / 32768.0f;
            float s = (as * tw[0] + ac * tw[1]) / 32768.0f;
            bin[0] += c * re - s * im;
            bin[1] += c * im + s * re;
        }
    }
    rx->probe_sync.energy = (half ? rx->probe_sync.energy : 0) + energy;
}

static int sync_fold_match(unsigned sym)
{
    float peak = 0.0f, rival = 0.0f;
    for (unsigned l = 0; l < 8u; l++) {
        const float *bin = rx->probe_sync.fold[l];
        float p = bin[0] * bin[0] + bin[1] * bin[1];
        if (l == ((sym >> 3) & 7u))
            peak = p;
        else if (p > rival)
            rival = p;
    }
    float e = 2.0f * rx->probe_sync.energy;
    if (e <= 0.0f || peak < 4.0f * e || peak < 1.2f * rival)
        return 0;
    if (!rx->sync_index || rx->probe_sync.first_verified)
        rx->fec_sync_ok = 1;
    if (!rx->sync_index)
        rx->first_sync_ratio = sqrtf(peak / e);
    return 1;
}
#endif

#if RX_PREFIX_RETRY
/* A tone on the acquisition grid gives f - u. Its phase advance gives
 * f modulo one bin. Use seven complete preamble windows, omitting the
 * uncertain leading edge. Keep the four bins either side of DC. */
static RX_APP_CODE int prefix_fit(void)
{
    union rx_prefix *p = &rx->prefix;
    unsigned k = 1;
    float best = 0.0f;
    for (unsigned j = 1; j < 8; ++j) {
        float power = 0.0f;
        for (unsigned i = 0; i < 7; ++i) {
            float *z = p->lines[i][j];
            power += z[0] * z[0] + z[1] * z[1];
        }
        if (power > best) {
            best = power;
            k = j;
        }
    }
    if (best < 20.0f)
        return 0;
    float avg = best / 7.0f;
    rx->snr_db = (10.0f * 0.43429448f) * logf((avg - 1.0f) / ((float)RX_N + 0.01f - avg));
    /* Search only the fractional part. Interpolate the maximum of
     * the 16-point periodogram of the seven complex observations. */
    float peak = 0.0f, power[16];
    unsigned bin = 0;
    for (unsigned h = 0; h < 16; ++h) {
        float x = 0.0f, y = 0.0f;
        for (unsigned i = 0; i < 7; ++i) {
            float *v = p->lines[i][k];
            unsigned a = (i * h) & 15u;
            const int16_t *w = RX_DSP.q_tw[(a & 7u) * (RX_N / 16u)];
            float c = a < 8u ? w[0] : -w[0], d = a < 8u ? w[1] : -w[1];
            x += v[0] * c - v[1] * d;
            y += v[0] * d + v[1] * c;
        }
        power[h] = x * x + y * y;
        if (power[h] > peak) {
            bin = h;
            peak = power[h];
        }
    }
    if (peak < 3.5f * 32768.0f * 32768.0f * best)
        return 0;
    float l = power[(bin + 15u) & 15u], r = power[(bin + 1u) & 15u];
    float f = ((float)bin + 0.5f * (r - l) / (2.0f * peak - l - r + 1e-9f)) / 16.0f;
    float c, d, x = 1.0f, y = 0.0f;
    lora_cossin(-2.0f * (float)M_PI * f, &c, &d);
    float a[3] = {0}, b[3] = {0};
    for (unsigned i = 0; i < 7; ++i) {
        for (unsigned j = 0; j < 3; ++j) {
            float *v = p->lines[i][k - 1u + j];
            a[j] += x * v[0] - y * v[1];
            b[j] += y * v[0] + x * v[1];
        }
        float next = c * x - d * y;
        y = c * y + d * x;
        x = next;
    }
    /* Complex three-bin interpolation of the coherently summed line. */
    float re = 2.0f * a[1] - a[0] - a[2], im = 2.0f * b[1] - b[0] - b[2];
    float residual = ((a[0] - a[2]) * re + (b[0] - b[2]) * im) / (re * re + im * im + 1e-9f);
    if (fabsf(residual) > 0.75f)
        return 0;
    rx->tone = (float)k - 4.0f + residual;
    rx->phase_cfo = lora_wrapf(f, 1.0f);
    rx->phase_cfo_known = 1u;
    return 1;
}

/* On a downchirp the corrected bin is twice the missing integer.
 * A common fractional rotation permits one transform per chirp. */
static RX_APP_CODE int prefix_step(void)
{
    unsigned i = rx->clock_index++;
    uint32_t sync = rx->t_grid + rx->lead * RX_N;
    /* The ring can contain older bytes from before a discontinuity.
     * Check both the live window and the current contiguous segment. */
    uint32_t first = sync - 7u * RX_N;
    if (spectral_work.probe_count || (int32_t)(first - spectral_work.history_start) < 0 ||
        !ring_holds(first))
        goto fail;
    /* Steps 0..6 and 10..16 consume one upchirp each. Steps 7 and
     * 17 fit the original and realigned grids, separated by the two
     * checks of the downchirps. No retry writes into either IQ ring. */
    if (i < 7u || (i >= 10u && i < 17u)) {
        unsigned row = i < 7u ? i : i - 10u;
        uint32_t at = sync - (7u - row) * RX_N;
        if (i >= 10u)
            at += rx->t_app - rx->t_grid;
        if ((int32_t)(at - spectral_work.history_start) < 0 || !ring_holds(at))
            goto fail;
        if ((int32_t)(dm.write_abs - at) < (int)RX_N) {
            --rx->clock_index;
            return 0;
        }
        const int8_t *s = history_samples(dm.ring[i < 7u ? 0 : rx->phase_first], at, RX_N, win_gather);
        s = center_symbol(weight_impulses(s, NULL));
        int16_t *bins = spectral_work.phase_bins;
        window_samples(s, RX_DOWN, i < 7u ? NULL : rx->rot, NULL, RX_N, bins);
        float total = 0.0f;
        for (unsigned j = 0; j < RX_N; ++j)
            total += mag[j];
        float scale = 1.0f / sqrtf(total / (float)RX_N + 1e-9f);
        for (unsigned j = 0; j < 9u; ++j) {
            unsigned index = RX_BIN(j - 4u);
            rx->prefix.lines[row][j][0] = bins[2u * index] * scale;
            rx->prefix.lines[row][j][1] = bins[2u * index + 1u] * scale;
        }
        return 1;
    }
    if (i == 7u) {
        if (!prefix_fit())
            goto fail;
        rot_build(rx->tone - 2.0f * rx->phase_cfo);
        for (unsigned j = 1u; j < (2u * RX_N); j += 2u)
            rx->rot[j] = rx->rot[j] == -32768 ? 32767 : -rx->rot[j];
        return 1;
    }
    if (i <= 9u) {
        uint32_t at = sync + (i - 6u) * RX_N;
        if ((int32_t)(dm.write_abs - at) < (int)RX_N) {
            --rx->clock_index;
            return 0;
        }
        const int8_t *s = history_samples(dm.ring[0], at, RX_N, win_gather);
        s = center_symbol(weight_impulses(s, NULL));
        window_samples(s, RX_UP, rx->rot, NULL, RX_N, NULL);
        float scale = 1.0f / (lora_median_power(mag, RX_N) + 1e-9f);
        float best = 0.0f;
        int whole = 0;
        int limit = (int)(RX_N * 0.18f);
        for (int j = -limit; j <= limit; ++j) {
            float v = mag[RX_BIN(2 * j)] * scale;
            if (i == 8u) {
                rx->prefix.down[j + limit] = v;
            } else {
                float prev = rx->prefix.down[j + limit];
                if (v >= 2.0f && prev >= 2.0f && v + prev > best) {
                    best = v + prev;
                    whole = j;
                }
            }
        }
        if (i == 8u)
            return 1;
        if (best < 14.0f)
            goto fail;
        rx->fc = rx->phase_cfo + (float)whole;
        rx->u = rx->fc - rx->tone;
        rx->cfo_hz = rx->fc * (LIVE_BW_HZ / RX_N);
        grid_place();
        rot_build(rx->fc);
        return 1;
    }
    /* A realigned peak still a whole bin away is evidence for the
     * wrong SFD branch, even if payload CRC could succeed there. */
    if (i == 17u) {
        float old = rx->fc;
        float move = (float)(int32_t)(rx->t_app - rx->t_grid) + 0.5f * (float)rx->phase_first;
        if (!prefix_fit() || fabsf(rx->tone) > 0.75f ||
            fabsf(lora_wrapf(rx->phase_cfo - old, 1.0f)) > 0.10f)
            goto fail;
        rx->fc = old + lora_wrapf(rx->phase_cfo - old, 1.0f);
        rx->tone += old - move;
        rx->u = rx->fc - rx->tone;
        rx->cfo_hz = rx->fc * (LIVE_BW_HZ / RX_N);
        grid_place();
        rx->sync_review = FOLD_CENTERED;
        rx->sync_index = 0u;
        rx->fec_sync_ok = 1u;
        rx->probe_sync.first_verified = 1u;
        return 1;
    }
    /* Recheck both sync symbols against competing network IDs.
     * SF6 can fold all eight tones directly. Longer symbols use a
     * single interpolated transform per tone, split from rotation setup. */
    unsigned half = i & 1u;
    uint32_t at = rx->t_app + (rx->lead + rx->sync_index) * RX_N;
    float move = (float)((int32_t)(rx->t_app - rx->t_grid)) + 0.5f * (float)rx->phase_first;
    unsigned sym = RX_BIN(rx->sync_index ? (RX_DSP.sync_word & 15u) << 3 : (RX_DSP.sync_word & 240u) >> 1);
    if (RX_SF == 6) {
        sync_fold(at, rx->u - move, half);
        if (!half)
            return 1;
        if (!sync_fold_match(sym))
            goto fail;
        float *wanted = rx->probe_sync.fold[sym >> 3];
        float power = wanted[0] * wanted[0] + wanted[1] * wanted[1];
        for (unsigned j = 0; j < 8; ++j) {
            float *v = rx->probe_sync.fold[j];
            if (j != (sym >> 3) && power < 2.0f * (v[0] * v[0] + v[1] * v[1]))
                goto fail;
        }
    } else {
        if (!half) {
            rot_build(rx->fc);
            return 1;
        }
        int pos = lora_lrintf(2048.0f * (rx->u - move));
        int ticks = (int)rx->phase_first + (pos >> 10);
        const int8_t *v = clock_window(at + (uint32_t)(ticks >> 1), (unsigned)ticks & 1u, pos & 1023);
        v = center_symbol(weight_impulses(v, NULL));
        window_samples(v, RX_DOWN, rx->rot, NULL, RX_N, NULL);
        float power = mag[sym];
        if (power < 8.0f * (lora_median_power(mag, RX_N) + 1e-9f))
            goto fail;
        for (unsigned j = 0; j < RX_N && j < 128u; j += 8u)
            if (j != sym && power < 2.0f * mag[j])
                goto fail;
    }
    if (++rx->sync_index < 2u)
        return 1;
    rx->clock_delay = rx->clock_up = rx->clock_ref = 0.0f;
    rx->clock_high_confidence = 0;
    if (!rx->cand && !rx->saw_crc_header && !rx->phase_probe_header)
        ++dm.stat[LORA_STAT_DETECTED];
    rx->phase_probe = PHASE_PROBE_DONE;
    rx->weak_downchirp = 0u;
#if LORA_RX_SHORT_TRACK
    rx->short_retry = 0;
#endif
    rx->cand = PREFIX_RETRY;
    restart_symbols();
    return 1;
fail:
    detection_failed();
    return 1;
}
#endif

static RX_APP_CODE int sync_verify_step(void)
{
    uint32_t start = rx->t_app + (packet_preamble() + rx->sync_index) * RX_N;
    if (!ring_holds(start)) {
        frame_lost();
        return 1;
    }
    unsigned sym = rx->sync_index ? (RX_DSP.sync_word & 0x0Fu) << 3 : (RX_DSP.sync_word & 0xF0u) >> 1;
    float move = (float)((int32_t)(rx->t_app - rx->t_grid)) + .5f * (float)rx->phase_first;
    unsigned expected = RX_BIN((unsigned)lora_lrintf(rx->tone + move) + sym);
    int reject;
#if LORA_RX_REFINE_SYNC
    enum { REVIEW = 1u, FAILED = 2u, RIVAL = 4u, FRACTION = 8u, RESCUE = 16u, VETO = 32u };
#if LORA_RX_SYNC_TAIL
#if LORA_RX_COHERENT
    enum { FOLD = 64u, SECOND = 128u, CHECK_WORD = 512u };
    if (rx->sync_review & FOLD) {
        unsigned half = (rx->sync_review & SECOND) != 0;
        sync_fold(start, rx->u - move, half);
        if (!half) {
            rx->sync_review |= SECOND;
            return 1;
        }
        reject = (rx->sync_review & FAILED) != 0;
        if (sync_fold_match(sym))
            reject = 0;
        else if (reject && !(rx->sync_review & FOLD_CENTERED) && !spectral_work.probe_count) {
            /* Both unmodified phases failed. Recheck each phase on
             * a separate pump step, keeping the same competing tones. */
            rx->sync_review = FOLD | FAILED | FOLD_CENTERED;
            return 1;
        }
        rx->sync_review = 0;
        goto resolved;
    }
#endif
    /* Recheck a disputed SF6 sync tone at the interpolated chip
     * position. Each FFT runs in a separate pump step. */
    if (rx->sync_review & FRACTION) {
        reject = (rx->sync_review & FAILED) != 0;
        if (!ring_holds(start - 1u)) {
            rx->sync_review = 0;
            goto decision;
        }
        float diff = rx->u - move;
        int ticks = (int)rx->phase_first - (diff < 0.0f);
        int frac = lora_lrintf((diff + (diff < 0.0f ? 0.5f : 0.0f)) * 2048.0f);
        const int8_t *samples = clock_window(start + (ticks >> 1), (unsigned)ticks & 1u, frac);
        unsigned v = RX_BIN((unsigned)lora_lrintf(rx->fc) + sym);
#if RX_PAIR_RETRY
        if (rx->sync_review & CHECK_WORD)
            samples = weight_impulses(samples, NULL);
#endif
        window_samples(samples, RX_DOWN, rx->rot, NULL, v, NULL);
        float alt = 0.0f;
        for (unsigned d = 8; d < RX_N; d += 8) {
            float p = mag[RX_BIN(v + d)];
            if (p > alt) alt = p;
        }
#if RX_PAIR_RETRY
        if (rx->sync_review & CHECK_WORD) {
            float noise = lora_median_power(mag, RX_N) + 1e-12f;
            /* Only a well resolved competing sync tone can veto a
             * previously accepted pair. After a second SFD search,
             * a weak opposite chirp needs positive sync evidence. */
            reject = (alt > 3.0f * mag[v] && alt >= 10.0f * noise) ||
                     (DEFERRED_PAIR == PAIR_AFTER_SYNC && rx->weak_downchirp &&
                      (mag[v] < 8.0f * noise || mag[v] < 1.5f * alt));
            rx->sync_review = 0;
            if (reject) {
                detection_failed();
                return 1;
            }
            goto accepted;
        }
#endif
        if ((rx->sync_review & RESCUE) && mag[v] > 0.0f && mag[v] >= 1.2f * alt) {
            reject = 0;
            if (!rx->sync_index || rx->probe_sync.first_verified)
                rx->fec_sync_ok = 1;
            if (!rx->sync_index)
                rx->first_sync_ratio = rx->probe_sync.review_ratio;
        }
        if ((rx->sync_review & VETO) && alt > 1.25f * mag[v])
            reject = 1;
        rx->sync_review = 0;
        goto decision;
    }
#endif
    if (rx->sync_review) {
        /* Rotate away the fractional bin. Compare the exact sync tones
         * rather than maxima selected from three bins of noise. */
        unsigned k = sync_window(dm.ring[rx->phase_first], start, RX_DOWN, rx->rot, 0, expected);
        float peak = mag[expected], other = 0.0f;
        for (unsigned d = 8; d < (unsigned)RX_N; d += 8) {
            float p = mag[RX_BIN(expected + d)];
            if (p > other)
                other = p;
        }
        reject = (rx->sync_review & FAILED) != 0;
        if ((rx->sync_review & RIVAL) && other > 1.25f * peak)
            reject = 1;
        else if (reject && peak >= other && peak >= 0.8f * mag[k]) {
            float noise = lora_median_power(mag, RX_N) + 1e-12f;
            if (peak >= 5.0f * noise) {
                reject = 0;
                if (!rx->sync_index)
                    rx->first_sync_ratio = sqrtf(peak / noise);
            }
        }
#if LORA_RX_SYNC_TAIL
        if (rx->probe_sync.confirmed || DEFERRED_PAIR) {
            float noise = lora_median_power(mag, RX_N) + 1e-12f;
            reject = peak < 1.2f * other || peak < 5.0f * noise || mag[k] > 1.2f * peak;
            if (!rx->sync_index)
                rx->first_sync_ratio = peak / noise;
            else if (rx->first_sync_ratio + peak / noise < 18.0f)
                reject = 1;
        }
        /* Restrict the extra test to the central carrier branch. */
        if (RX_SF == 6 && fabsf(rx->fc) < RX_N * 0.18f) {
            float noise = lora_median_power(mag, RX_N) + 1e-12f;
            unsigned verdict = peak >= 1.1f * other && peak >= 5.0f * noise ? RESCUE :
                               (other > peak ? VETO : 0u);
            if (verdict && (reject || !rx->fec_sync_ok || verdict == VETO)) {
                rx->probe_sync.review_ratio = rx->probe_sync.confirmed ? peak / noise : sqrtf(peak / noise);
                rx->sync_review = FRACTION | verdict | (reject ? FAILED : 0u);
                rot_build(lora_wrapf(rx->fc, 1.0f));
                return 1;
            }
        }
#endif
        rx->sync_review = 0;
        goto decision;
    }
#endif
    unsigned k = sync_window(dm.ring[rx->phase_first], start, RX_DOWN, 0, 0, expected);
    float ratio = peak_ratio(k);
    if (!rx->sync_index) {
        rx->first_sync_ratio = ratio;
        rx->fec_sync_ok = 1;
    }
#if LORA_RX_SOFT_FEC || LORA_RX_JOINT_SYNC || LORA_RX_REFINE_SYNC
    /* Share the strongest competing sync nibble across the three tests. */
    float rival = 0.0f;
    for (unsigned d = 8; d < (unsigned)RX_N; d += 8) {
        for (unsigned i = 0; i < 3u; i++) {
            float p = mag[RX_BIN(expected + d + i - 1u)];
            if (p > rival)
                rival = p;
        }
    }
#endif
#if LORA_RX_SOFT_FEC
#if LORA_RX_SYNC_TAIL
    if (RX_SF == 6 && rx->sync_index)
        rx->probe_sync.first_verified = rx->fec_sync_ok;
#endif
    if (ratio < 3.0f || rival > mag[k])
        rx->fec_sync_ok = 0;
#endif
    /* With one weak downchirp both sync peaks must reach 5, and at
     * least one must reach 8. */
    reject = ratio < (rx->weak_downchirp ? 5.0f : 3.0f) ||
                 (rx->weak_downchirp && rx->sync_index && ratio < 8.0f && rx->first_sync_ratio < 8.0f);
#if LORA_RX_JOINT_SYNC
    /* A verified train plus mandatory CRC permits pooling the two sync
     * powers. Each nibble still needs evidence of its own. */
    if (RX_SF < 8 && dm.require_crc && rx->lead >= 3u &&
        (rx->weak_downchirp || (reject && rx->snr_db < -1.0f)))
        reject = ratio < 2.0f || (rx->sync_index &&
                 ratio * ratio + rx->first_sync_ratio * rx->first_sync_ratio < 18.0f);
    if (dm.require_crc && rival > (RX_SF == 7 ? 1.6f : 3.0f) * mag[k])
        reject = 1;
#endif
#if LORA_RX_REFINE_SYNC
    if ((RX_SF == 6 || DEFERRED_PAIR) && dm.require_crc && rx->lead >= 2u) {
#if LORA_RX_SYNC_TAIL
        /* Both nibbles of a recovered pair need independent confirmation
         * on the exact aligned bins, including a competing-word check. */
        if (rx->probe_sync.confirmed || DEFERRED_PAIR) {
            rx->sync_review = REVIEW | FAILED;
            rot_build(lora_wrapf(rx->tone + move, 1.0f));
            return 1;
        }
#endif
        if (reject || rival > 0.75f * mag[k] || (LORA_RX_SYNC_TAIL && ratio < 3.0f)) {
            rx->sync_review = REVIEW | (reject ? FAILED : 0u) | (rival > 0.8f * mag[k] ? RIVAL : 0u);
            rot_build(lora_wrapf(rx->tone + move, 1.0f));
            return 1; /* second FFT on a separate pump step */
        }
    }
decision:
#if LORA_RX_SYNC_TAIL && LORA_RX_COHERENT
    if (RX_SF == 6 && dm.require_crc && rx->lead >= 2u && rx->snr_db < 0.0f &&
        fabsf(rx->fc) < RX_N * 0.18f && (reject || !rx->fec_sync_ok) &&
        (!rx->weak_downchirp || rx->probe_sync.aligned_sfd)) {
        rx->sync_review = FOLD | (reject ? FAILED : 0u);
        return 1;
    }
resolved:
#endif
#endif
    if (reject) {
#if RX_PAIR_RETRY && LORA_RX_JOINT_SYNC
        /* A spurious SFD peak changes both the carrier and the grid.
         * Return to the measured preamble once, before the clock fit
         * reuses probe_sync. The deferred path independently checks
         * the other aligned downchirp and both sync tones. */
        if (RX_SF == 6 && dm.require_crc && rx->lead >= 2u && rx->snr_db < 0.0f &&
            !DEFERRED_PAIR && !spectral_work.probe_count && ring_holds(rx->t_grid)) {
            rx->probe_sync.deferred = PAIR_AFTER_SYNC;
            rx->bridged = 0;
            rx->sfd_symbol = 0;
            rx->t_app = rx->t_grid;
            rx->preamble_noise = 0.0f;
            rx->stage = P_SFD;
            return 1;
        }
#endif
        detection_failed();
    } else {
#if RX_PAIR_RETRY
        /* Review a disputed final tone on the interpolated grid, one
         * transform per step. Never apply this veto at the band edge. */
        if (rx->sync_index && dm.require_crc && (!rx->fec_sync_ok || DEFERRED_PAIR == PAIR_AFTER_SYNC) &&
            rx->snr_db < 0.0f &&
            fabsf(rx->fc) < RX_N * 0.18f && ring_holds(start - 1u)) {
            rx->sync_review = FRACTION | CHECK_WORD;
            rot_build(lora_wrapf(rx->fc, 1.0f));
            return 1;
        }
accepted:
#endif
        if (++rx->sync_index != 2u)
            return 1;
        /* Different acquisition peaks can converge on the same SFD. A
         * nearby lock can still have worse timing, so let both try their
         * headers until a decoder has validated one. */
        for (unsigned i = 0; i < RX_CANDIDATES; i++) {
            struct rx_candidate *other = &RX_CONTEXTS[i];
            if (other == rx || !other->pending || (other->stage != P_CLOCK && other->stage != P_SYMBOLS) ||
                !same_sync(rx, other))
                continue;
            if (other->stage == P_SYMBOLS && !other->first) {
#if SPECTRAL_PHASE
                if (other->clock_tracking && !other->fixed_clock_reserved && other->has_crc && other->plen >= 24u) {
                    start_fixed_clock(other, rx);
                    return 1;
                }
#endif
                frame_done(candidate_end());
                return 1;
            }
        }
#if SPECTRAL_PHASE
        if (rx->phase_cfo_known) {
            float delta = lora_wrapf(rx->phase_cfo - rx->fc, 1.0f);
            if (fabsf(delta) >= 0.04f && fabsf(delta) <= 0.30f)
                rx->phase_rotation = delta;
        }
#endif
        dm.stat[LORA_STAT_DETECTED]++;
#if SPECTRAL_PHASE
        if (rx->lead >= 5u && rx->clock_tracking) {
            float move = (float)((int32_t)(rx->t_app - rx->t_grid)) + 0.5f * (float)rx->phase_first;
            rot_build(lora_wrapf(rx->tone + move, (float)RX_N));
            rx->clock_index = 0;
            rx->stage = P_CLOCK;
            return 1;
        }
#endif
        symbols_start();
    }
    return 1;
}
#endif
#endif

#if !LORA_SYNC_BERNIER
/* Sync alignment: one offset of the -3..+3 chip search per call, scored by
 * the magnitude at the two known sync bins. */
static int sync_step(void)
{
    if (!ring_holds(rx->t_app)) {
        frame_lost();
        return 1;
    }
    unsigned w = rx->t_app + (unsigned)((int)dm.preamble + rx->off) * RX_N;
    if ((int32_t)(dm.write_abs - (w + 2u * RX_N)) < 0)
        return 0;
    float qo = 0;
    for (unsigned j = 0; j < 2u; j++) {
        unsigned sym = j ? (RX_DSP.sync_word & 0x0Fu) << 3 : (RX_DSP.sync_word & 0xF0u) >> 1;
        window(dm.ring[0], (w + j * RX_N), RX_DOWN, 0);
        qo += mag[sym] / (lora_median_power(mag, RX_N) + 1e-12f);
    }
    if (qo > rx->best_q) {
        rx->best_q = qo;
        rx->best_off = rx->off;
    }
    if (++rx->off > 3) {
        rx->t_app = (uint32_t)((int)rx->t_app + rx->best_off);
        rx->stage = P_LAMBDA;
        rx->lam_r = 0;
        rx->lam = 0;
    }
    return 1;
}

#endif

/* Fractional timing offset: the mean fractional peak position over the
 * preamble windows, which also yields the SNR estimate. One window per call.
 * Under LORA_SYNC_BERNIER it is the whole tone, kept modulo the FFT span.
 * The mean is circular: fractions just below and just above a bin differ by
 * a whole bin as numbers, and a plain mean would cancel them into nonsense. */
static RX_APP_CODE int lambda_step(void)
{
#if LORA_SPECTRAL_RX
    if (packet_preamble() < 2u) {
        detection_failed();
        return 1;
    }
#endif
    unsigned n_pre = packet_preamble() > 2u ? packet_preamble() - 1u : 2u;
    const unsigned max_windows = sizeof(rx->preamble_snr) / sizeof(rx->preamble_snr[0]);
    if (n_pre > max_windows)
        n_pre = max_windows;
    if (!ring_holds(rx->t_app)) {
        frame_lost();
        return 1;
    }
    unsigned w = rx->t_app + rx->lam_r * RX_N;
    if ((int32_t)(dm.write_abs - (w + RX_N)) < 0)
        return 0;
#if LORA_TIMING_PHASE || LORA_SYNC_BERNIER
    float off;
#if LORA_SPECTRAL_RX
    unsigned k = window_near(dm.ring[0], w, RX_DOWN, 0, &off, preamble_hint(w));
#else
    unsigned k = window_off(dm.ring[0], w, RX_DOWN, 0, &off);
#endif
    float frac = lora_wrapf((float)k + off, LORA_TONE_WRAP); /* the tone's position, mod one bin */
#else
    unsigned k = window(dm.ring[0], w, RX_DOWN, 0);
    float pos = lora_peak_position(mag, k, RX_N);
    float frac = lora_wrapf(pos - (float)lora_lrintf(pos), 1.0f);
#endif
#if LORA_LAMBDA_CIRCULAR
    /* circular mean: relative to the first measurement, so fractions on
     * either side of a bin keep their small true difference */
    if (rx->lam_r == 0)
        rx->lam_ref = frac;
    else
        rx->lam += lora_wrapf(frac - rx->lam_ref, LORA_TONE_WRAP);
#else
    rx->lam += frac; /* the audited plain mean */
#endif
    /* Measure the tracked chirp and its leakage, then subtract the
     * noise contribution of those five bins. Peaks elsewhere are noise
     * and interference. Take the median across preamble symbols. */
    float total = 0.0f, tone = 0.0f;
    for (unsigned j = 0; j < RX_N; j++)
        total += mag[j];
    for (unsigned j = RX_N - 2u; j <= RX_N + 2u; j++)
        tone += mag[RX_BIN(k + j)];
    float rest = total > tone ? total - tone : 0.0f;
    float noise = rest * (1.0f / (float)(RX_N - 5u));
    float signal = tone - 5.0f * noise;
    float ratio = signal > 0.0f ? signal / ((float)RX_N * noise + 1e-12f) : 0.0f;
    unsigned j = rx->lam_r;
    while (j && rx->preamble_snr[j - 1u] > ratio) {
        rx->preamble_snr[j] = rx->preamble_snr[j - 1u];
        j--;
    }
    rx->preamble_snr[j] = ratio;
    if (++rx->lam_r < n_pre)
        return 1;

#if LORA_LAMBDA_CIRCULAR
    rx->lam = lora_wrapf(rx->lam_ref + rx->lam / (float)(n_pre - 1u), LORA_TONE_WRAP);
#else
    rx->lam = rx->lam / (float)n_pre; /* cancels near a bin boundary */
#endif
    rx->lam0 = lora_wrapf(rx->lam, 1.0f);
    float r = rx->preamble_snr[n_pre / 2u];
    rx->snr_db = r > 1e-9f ? (10.0f * 0.43429448f) * logf(r) : -90.0f;
#if LORA_SYNC_BERNIER
    rx->tone = rx->lam; /* T = f - u on the detector's grid */
    rx->t_grid = rx->t_app;
    rx->stage = P_SFD;
    TRACE("lora: grid %u, tone %+.3f, snr %.1f dB\n", rx->t_grid, rx->tone, rx->snr_db);
#else
    rx->stage = P_SYMBOLS;
    rx->cand = 0;
    rx->cand_score = 0.0f;
#if LORA_TIMING_PHASE
    rx->phase_first = fabsf(rx->lam0) > 0.25f;
#endif
    cand_params(&rx->phase, &rx->lam);
    rot_build(rx->lam);
    rx->sym_i = 0;
    rx->collected = 0;
    rx->nib_len = 0;
    rx->first = 1;
    TRACE("lora: start %u, cfo %d Hz, lam %.3f, snr %.1f dB\n", rx->t_app, (int)rx->cfo_hz, rx->lam0,
          rx->snr_db);
#endif
    return 1;
}

#if LORA_SYNC_BERNIER
/* The symbols of candidate 0 */
static void symbols_start(void)
{
#if LORA_RX_SHORT_TRACK
    rx->short_retry = 0;
#endif
    rx->cand = 0;
    restart_symbols();
}
#endif

static RX_APP_CODE int decoder_step(void)
{
    switch (rx->stage) {
    case P_SCANBACK: return scanback_step();
    case P_SFD: return sfd_step();
#if !LORA_SYNC_BERNIER
    case P_SYNC: return sync_step();
#endif
    case P_LAMBDA: return lambda_step();
#if LORA_SYNC_BERNIER
    case P_SFD2: return sfd2_step();
#if LORA_SPECTRAL_RX
    case P_FIND_SYNC: return find_sync_step();
#if SPECTRAL_PHASE
    case P_CLOCK: return clock_step_packet();
#endif
#if RX_PHASE_RETRY
#if RX_PREFIX_RETRY
    case P_PREFIX: return prefix_step();
#endif
    case P_DC_CHECK:
    case P_PHASE_CHECK: return phase_check_step();
#endif
    case P_SFD_VERIFY: return sfd_verify_step();
    case P_SYNC_VERIFY: return sync_verify_step();
#endif
#endif
    default: return symbol_step();
    }
}

/* ---- the pump ----------------------------------------------------------- */

/* Feed a piece of the unit being consumed, or start the next one.
 *
 * Units are consumed by sequence, not by slot parity: the producer tags every
 * unit and the consumer takes whichever slot holds the sequence it waits for.
 * When the waited-for unit never arrived, the smallest later unit is adopted
 * and the hole is counted exactly - a dropped unit can no longer leave the
 * consumer blocked on a parity slot that will never be written. */
static void discard_interrupted_candidates(uint32_t start)
{
    for (unsigned i = 0; i < RX_CANDIDATES; i++) {
        if (RX_CONTEXTS[i].pending) {
            dm.stat[LORA_STAT_LOST]++;
            RX_CONTEXTS[i].pending = 0;
        }
    }
#if LORA_SPECTRAL_RX
    dm.scan_abs = start;
    spectral_work.spectra = 0;
    spectral_work.probe_lost += spectral_work.probe_count;
    spectral_work.probe_count = 0;
    spectral_work.history_start = start;
    memset(spectral_work.next_probe, 0, sizeof(spectral_work.next_probe));
#else
    (void)start;
#endif
}

static int feed_step(void)
{
    if (dm.slot_pos == 0) {
        unsigned want_slot = SLOTS;
        for (unsigned i = 0; i < SLOTS; i++)
            if (dm.slot_seq[i] == dm.next_seq)
                want_slot = i;
        if (want_slot == SLOTS) {
            /* next_seq is not here: adopt the earliest later unit if one
             * arrived. Both slots hold sequences > next_seq or nothing. */
            uint32_t best = 0;
            for (unsigned i = 0; i < SLOTS; i++) {
                uint32_t q = dm.slot_seq[i];
                if (q != SLOT_FREE && q > dm.next_seq && (best == 0 || q < best))
                    best = q;
            }
            if (best == 0) {
#if LORA_RX_SPLIT
                if (dm.split && __atomic_load_n(&rx_frontend.input_done, __ATOMIC_ACQUIRE)) {
                    unsigned end = __atomic_load_n(&rx_frontend.input_end, __ATOMIC_ACQUIRE);
                    if (end != dm.next_seq) {
                        dm.stat[LORA_STAT_GAPS] += end - dm.next_seq;
                        dm.next_seq = end;
                        __atomic_store_n(&rx_frontend.input_read, end, __ATOMIC_RELEASE);
                        return 1;
                    }
                }
#endif
                return 0;
            }
            TRACE("lora: gap of %u units at %u, resuming at %u%s\n", best - dm.next_seq, dm.next_seq,
                  best, rx->pending ? ", frame dropped" : "");
            dm.stat[LORA_STAT_GAPS] += best - dm.next_seq;
            dm.next_seq = best;
#ifdef ESPDR_STANDARD_PHY
            lora_resampler_reset(&resampler);
#if LORA_RX_PRECISION
            clock_trim = (struct lora_clock) { 0 };
#endif
#endif
#ifdef GLORA_AIR14
            air14_gap();
#endif
            discard_interrupted_candidates(dm.write_abs);
#if LORA_RX_SPLIT
            if (dm.split) {
                dm.input_gap = dm.write_abs;
                publish_chips();
            }
#endif
            return 1;
        }
        LORA_BARRIER();
        dm.feed_slot = want_slot;
#if LORA_AGC && LORA_RX_SPLIT
        if (dm.split && rx_frontend.gain_pending) {
            unsigned applied = __atomic_load_n(&rx_frontend.gain_applied, __ATOMIC_ACQUIRE);
            if (applied && (int32_t)(dm.next_seq - rx_frontend.gain_seq) >= 0) {
                rx_frontend.gain_pending = 0;
                __atomic_store_n(&rx_frontend.gain_applied, 0u, __ATOMIC_RELAXED);
                unsigned gain = applied & 0xffu;
                if (gain) {
                    lora_agc_record_step(gain, (applied >> 8) & 1u);
                    dm.dc_k = 0;
                }
            }
        }
#endif
#if LORA_AGC
        if (lora_agc_state.enabled || lora_agc_state.hold_steps)
            lora_agc_adc(dm.slot_adc_checked[want_slot], dm.slot_adc_rails[want_slot]);
#endif
    }
    unsigned s = dm.feed_slot;
    unsigned n = dm.slot_len[s];
    unsigned left = n - dm.slot_pos;
    unsigned take = left > FEED_STEP ? FEED_STEP : left;
#if LORA_RX_SPLIT
    if (dm.split) {
        /* A supported resampler can never make more than two chips per input. */
        __atomic_store_n(&rx_frontend.chip_limit, dm.write_abs + 2u * take, __ATOMIC_RELEASE);
        LORA_BARRIER();
    }
#endif
#if LORA_RX_PRECISION
    if (dm.slot_frac[s]) {
        feed_cs16(RX_SLOTS[s] + 4u * dm.slot_pos, take, dm.slot_frac[s] - 1u);
    } else
#endif
    {
        const uint8_t *samples = RX_SLOTS[s] + 2u * dm.slot_pos;
#ifdef ESPDR_STANDARD_PHY
        if (bandwidth_hz != NBLORA_BW_DEFAULT) {
            uint8_t converted[2u * (FEED_STEP + LORA_WIDE_EXTRA)];
            unsigned out;
#if LORA_RX_PRECISION
            if (bandwidth_hz == NBLORA_BW_WIDE && clock_tenths_ppm)
                out = lora_resample_wide_clock(&resampler, samples, take, converted, 0, clock_step_wide);
            else
#endif
                out = lora_resample(&resampler, samples, take, converted, bandwidth_hz == NBLORA_BW_WIDE);
            feed(converted, out);
        } else
#endif
            feed(samples, take);
    }
    dm.slot_pos += take;
#if LORA_RX_SPLIT
    if (dm.split)
        publish_chips();
#endif
#if LORA_SPECTRAL_RX
    if (dm.write_abs - spectral_work.history_start >= RX_HISTORY_CHIPS)
        spectral_work.history_start = dm.write_abs - RX_HISTORY_CHIPS + 1u;
#endif
    if (dm.slot_pos < n)
        return 1;
    dm.slot_pos = 0;
    dm.slot_seq[s] = SLOT_FREE;
    LORA_BARRIER();
    dm.next_seq++;
#if LORA_RX_SPLIT
    if (dm.split)
        __atomic_store_n(&rx_frontend.input_read, dm.next_seq, __ATOMIC_RELEASE);
#endif
    /* Refill without carry: in live capture the pump runs inside the poll
     * wait, and carried credit would let one poll burst past the bank
     * switch deadline. (The self-test runs with the budget off.) */
    if (
#if LORA_RX_SPLIT
        !dm.split &&
#endif
        dm.allowance < dm.budget_unit)
        dm.allowance = dm.budget_unit;
    return 1;
}

static inline int feed_pending(void)
{
    if (dm.slot_pos != 0)
        return 1;
    for (unsigned i = 0; i < SLOTS; i++)
        if (dm.slot_seq[i] != SLOT_FREE)
            return 1;
    return 0;
}

#if LORA_RX_SPLIT
struct chip_snapshot {
    uint32_t end, pos, gap;
};

static int read_chip_snapshot(struct chip_snapshot *snapshot)
{
    uint32_t version = __atomic_load_n(&rx_frontend.chip_version, __ATOMIC_ACQUIRE);
    if (version & 1u)
        return 0;
    snapshot->end = __atomic_load_n(&rx_frontend.chip_end, __ATOMIC_RELAXED);
    snapshot->pos = __atomic_load_n(&rx_frontend.chip_pos, __ATOMIC_RELAXED);
    snapshot->gap = __atomic_load_n(&rx_frontend.gap_at, __ATOMIC_RELAXED);
    LORA_BARRIER();
    return version == __atomic_load_n(&rx_frontend.chip_version, __ATOMIC_RELAXED);
}

static int frontend_spectrum(void)
{
    struct chip_snapshot chips;
    if (!read_chip_snapshot(&chips))
        return 0;
    if (chips.gap != rx_frontend.scan_gap) {
        rx_frontend.scan = rx_frontend.scan_gap = chips.gap;
    }
    uint32_t start = rx_frontend.scan;
    uint32_t available = chips.end - start;
    if (available < RX_N)
        return 0;
    if (available >= RX_HISTORY_CHIPS - 8u) {
        unsigned skipped = (available - (RX_HISTORY_CHIPS - 8u)) / RX_N + 1u;
        rx_frontend.scan += skipped * RX_N;
        rx_frontend.skipped += skipped;
        return 1;
    }

    unsigned head = __atomic_load_n(&rx_frontend.produced, __ATOMIC_RELAXED);
    unsigned tail = __atomic_load_n(&rx_frontend.consumed, __ATOMIC_ACQUIRE);
    if (head - tail >= RX_FFT_QUEUE)
        return 0;

    struct rx_fft_window *window = fft_window(head % RX_FFT_QUEUE);
    int8_t samples[2u * LORA_STORAGE_N];
    unsigned idx = history_index(start, chips.end, chips.pos);
    const int8_t *source = history_samples_at(dm.ring[0], idx, RX_N, samples);
    lora_chip_fft_bins(&RX_DSP, source, window->bins);
    LORA_BARRIER();
    /* Discard the result if the application replaced any of its input. */
    if (__atomic_load_n(&rx_frontend.chip_limit, __ATOMIC_ACQUIRE) - start >= RX_HISTORY_CHIPS - 8u)
        return 0;
    window->start = start;
    rx_frontend.scan += RX_N;
    rx_frontend.windows++;
    __atomic_store_n(&rx_frontend.produced, head + 1u, __ATOMIC_RELEASE);
    frontend_notify();
    return 1;
}

int lora_demod_frontend_step(uint32_t budget)
{
#if LORA_RUNTIME_SF
    if (budget < rx_profile.fft_cycles)
        return 0;
#else
    if (budget < LORA_RF_FFT_CYCLES)
        return 0;
#endif
    uint32_t started = LORA_CPU_CYCLES();
    int more = frontend_spectrum();
    uint32_t used = LORA_CPU_CYCLES() - started;
    if (used > rx_frontend.step_max)
        rx_frontend.step_max = used;
    return more;
}

void lora_demod_bank_flip(uint32_t next_sequence, uint32_t late_ticks)
{
    if (late_ticks > rx_frontend.flip_late_max)
        rx_frontend.flip_late_max = late_ticks;
#if LORA_AGC
    unsigned request = __atomic_load_n(&rx_frontend.gain_request, __ATOMIC_ACQUIRE);
    if (!request)
        return;
    unsigned gain = request & 0xffu;
    unsigned busy = __atomic_load_n(&rx_frontend.decoder_busy, __ATOMIC_ACQUIRE);
    uint32_t started = LORA_CPU_CYCLES();
    if ((busy && !(request >> 8)) || lora_agc_apply(gain) != 0)
        gain = 0;
    rx_frontend.gain_seq = next_sequence;
    __atomic_store_n(&rx_frontend.gain_request, 0u, __ATOMIC_RELAXED);
    __atomic_store_n(&rx_frontend.gain_applied, 0x200u | (busy << 8) | gain, __ATOMIC_RELEASE);
    uint32_t used = LORA_CPU_CYCLES() - started;
    if (used > rx_frontend.gain_step_max)
        rx_frontend.gain_step_max = used;
#else
    (void)next_sequence;
#endif
}

void lora_demod_frontend_finish(void)
{
    __atomic_store_n(&rx_frontend.input_done, 1u, __ATOMIC_RELEASE);
    frontend_notify();
    uint32_t started = LORA_CPU_CYCLES();
    struct chip_snapshot chips = { 0 };
    while (LORA_CPU_CYCLES() - started < 24000000u) {
        if (lora_demod_frontend_step(UINT32_MAX))
            continue;
        unsigned input_read = __atomic_load_n(&rx_frontend.input_read, __ATOMIC_ACQUIRE);
        unsigned input_end = __atomic_load_n(&rx_frontend.input_end, __ATOMIC_ACQUIRE);
        if (read_chip_snapshot(&chips) && input_read == input_end && chips.end - rx_frontend.scan < RX_N)
            return;
    }
    if (read_chip_snapshot(&chips))
        rx_frontend.skipped += (chips.end - rx_frontend.scan) / RX_N;
}

static int consume_spectrum(void)
{
    unsigned tail = __atomic_load_n(&rx_frontend.consumed, __ATOMIC_RELAXED);
    unsigned head = __atomic_load_n(&rx_frontend.produced, __ATOMIC_ACQUIRE);
    if (head == tail)
        return 0;
    const struct rx_fft_window *window = fft_window(tail % RX_FFT_QUEUE);
    uint32_t start = window->start;
    if ((int32_t)(start - spectral_work.history_start) >= 0) {
        if (start != dm.scan_abs)
            spectral_work.spectra = 0;
        dm.scan_abs = start + RX_N;
        int16_t *bins = spectral_work.bins[spectral_work.spectrum_head];
        for (unsigned k = 0; k < RX_N; k++) {
            unsigned i = RX_DSP.fft_rev[k];
            int32_t re = window->bins[2u * i], im = window->bins[2u * i + 1u];
            bins[2u * k] = (int16_t)re;
            bins[2u * k + 1u] = (int16_t)im;
            mag[k] = (float)((uint32_t)(re * re) + (uint32_t)(im * im));
        }
        search_spectrum(start);
    } else {
        dm.stat[LORA_STAT_SCAN_SKIP]++;
    }
    __atomic_store_n(&rx_frontend.consumed, tail + 1u, __ATOMIC_RELEASE);
    return 1;
}
#endif

#ifdef LORA_PUMP_PAYLOAD_CYCLES
static int partial_block_ready(void)
{
    if (!rx->pending || rx->stage != P_SYMBOLS)
        return 0;
    unsigned block_symbols = rx->first ? 8u : 4u + rx->cr;
    if (rx->collected + 1u >= block_symbols)
        return 0;
    struct symbol_window w = symbol_window();
    return symbol_window_ready(w) && ring_holds(w.oldest);
}
#endif

enum pump_mode { PUMP_NORMAL, PUMP_FEED, PUMP_PAYLOAD };

#if LORA_SPECTRAL_RX
static RX_APP_CODE int run_ready_decoder(enum pump_mode mode)
{
#ifndef LORA_PUMP_PAYLOAD_CYCLES
    (void)mode;
#endif
    for (unsigned i = 0; i < RX_CANDIDATES; i++) {
        unsigned slot = spectral_work.next_candidate;
        spectral_work.next_candidate = (slot + 1u) % RX_CANDIDATES;
        rx = &RX_CONTEXTS[slot];
#ifdef LORA_PUMP_PAYLOAD_CYCLES
        if (mode == PUMP_PAYLOAD && !partial_block_ready())
            continue;
#endif
        if (rx->pending) {
#if LORA_FFT_AES3 && !LORA_RX_Q15
            RX_DSP.cached_rotation = rx->rot;
            RX_DSP.q_rotation = rx->q_rot;
#endif
            if (decoder_step())
                return 1;
        }
    }
    return 0;
}
#endif

/* Feed has priority. Each invocation executes a bounded detector or decoder
 * step. The spectral detector can enqueue peaks even during payload retries. */
static inline int pump_step(enum pump_mode mode)
{
    if (feed_pending())
        return feed_step();
#if LORA_SPECTRAL_RX
    if (mode == PUMP_NORMAL && (spectral_step() || admit_probe()))
        return 1;
    return run_ready_decoder(mode);
#else
    (void)mode;
    if (rx->pending)
        return decoder_step();
#if LORA_DETECT_AC
    if (!dm.ac_trig)
        return 0;
#endif
    return detect_step();
#endif
}

#if LORA_RX_SPLIT
static int pump_split(void)
{
    uint32_t started = LORA_CPU_CYCLES();
    /* Sample before checking queues. Publications during that check must
     * invalidate the cached idle result on the next call. */
    uint32_t epoch = __atomic_load_n(&rx_frontend.work_epoch, __ATOMIC_ACQUIRE);
    if (dm.backend_idle && dm.backend_epoch == epoch) {
        dm.cycles += LORA_CPU_CYCLES() - started;
        return 0;
    }
    int have_input = feed_pending() ||
        (__atomic_load_n(&rx_frontend.input_done, __ATOMIC_ACQUIRE) &&
         dm.next_seq != __atomic_load_n(&rx_frontend.input_end, __ATOMIC_ACQUIRE));
    int worked = have_input && feed_step();
#ifdef GLORA_AIR14
    if (dm.require_crc && air14_ready()) {
        unsigned at = air14_cursor();
        if (dm.write_abs - at >= RX_HISTORY_CHIPS - 8u) {
            air14_overrun();
        } else if (dm.write_abs - at >= 64u) {
            int8_t a[128], b[128];
            const uint8_t *x = (const uint8_t *)history_samples(dm.ring[0], at, 64, a);
            const uint8_t *y = (const uint8_t *)history_samples(dm.ring[1], at, 64, b);
            air14_append(x, y);
        }
    }
#endif
#ifdef LORA_RX_PAYLOAD_PRIORITY
    // In the widest profile, other acquisition attempts can overtake an
    // already validated long payload. Give its tracked clock one symbol
    // before the next round-robin step when it trails by >2048 chips.
    // Feed still has priority. Leave the fallback clock and probes queued.
    if (!worked && bandwidth_hz == NBLORA_BW_WIDE && RX_SF < 8) {
        for (unsigned i = 0; i < RX_CANDIDATES; ++i) {
            struct rx_candidate *c = &RX_CONTEXTS[i];
            if (!c->pending || c->stage != P_SYMBOLS || c->first || !c->has_crc || c->fixed_clock)
                continue;
            rx = c;
            if ((int32_t)(dm.write_abs - candidate_end()) > 2048 && decoder_step()) {
                worked = 1;
                break;
            }
        }
    }
#endif
    for (unsigned i = 0; i < 3u && !worked; i++) {
        unsigned stage = dm.backend_stage;
        dm.backend_stage = (stage + 1u) % 3u;
        if (stage == 0u)
            worked = consume_spectrum();
        else if (stage == 1u)
            worked = admit_probe();
        else
            worked = run_ready_decoder(PUMP_NORMAL);
    }
#if LORA_AGC
    unsigned busy = spectral_work.probe_count != 0u;
    for (unsigned i = 0; i < RX_CANDIDATES; i++)
        busy |= RX_CONTEXTS[i].pending;
    __atomic_store_n(&rx_frontend.decoder_busy, busy, __ATOMIC_RELEASE);
#endif
    dm.backend_idle = !worked;
    dm.backend_epoch = epoch;
    uint32_t used = LORA_CPU_CYCLES() - started;
    dm.cycles += used;
    if (used > dm.step_max)
        dm.pump_max = dm.step_max = used;
    return worked;
}
#endif

static int idle(void)
{
#if LORA_SPECTRAL_RX
    if (feed_pending() || dm.write_abs - dm.scan_abs >= RX_N || spectral_work.probe_count)
        return 0;
    for (unsigned i = 0; i < RX_CANDIDATES; i++)
        if (RX_CONTEXTS[i].pending)
            return 0;
    return 1;
#else
    if (feed_pending() || rx->pending)
        return 0;
#if LORA_DETECT_AC
    return !dm.ac_trig || dm.scan_abs + RX_N > dm.write_abs;
#else
    return dm.scan_abs + RX_N > dm.write_abs;
#endif
#endif
}

static int budget_spent(uint32_t start)
{
    return dm.budget_unit != 0 &&
           (dm.allowance == 0 || LORA_CPU_CYCLES() - start >= LORA_PUMP_SLICE_CYCLES);
}

static inline __attribute__((always_inline)) int pump(enum pump_mode mode)
{
    if (!dm.enabled || (mode == PUMP_FEED ? !feed_pending() : idle()))
        return 0;
    uint32_t start = LORA_CPU_CYCLES(), step_start = start;
    int more = mode == PUMP_FEED ? feed_step() : pump_step(mode);
    for (;;) {
        uint32_t now = LORA_CPU_CYCLES();
        if (now - step_start > dm.step_max) /* the step bound of LORA_PUMP_CALL_CYCLES, metered */
            dm.step_max = now - step_start;
        if (!more || mode != PUMP_NORMAL || budget_spent(start))
            break;
        step_start = LORA_CPU_CYCLES();
        more = pump_step(PUMP_NORMAL);
    }
    uint32_t used = LORA_CPU_CYCLES() - start;
#ifdef LORA_PUMP_PAYLOAD_CYCLES
    if (mode == PUMP_PAYLOAD && used > dm.poll_payload_max)
        dm.poll_payload_max = used;
#endif
    dm.cycles += used;
    if (used > dm.pump_max)
        dm.pump_max = used;
    if (dm.budget_unit)
        dm.allowance = used < dm.allowance ? dm.allowance - used : 0;
    return more;
}

int lora_demod_pump(void)
{
#if LORA_RX_SPLIT
    if (dm.split)
        return pump_split();
#endif
    return pump(PUMP_NORMAL);
}

#ifdef ESPDR_STANDARD_PHY
void lora_demod_pump_feed(void)
{
    (void)pump(PUMP_FEED);
}
#ifdef LORA_PUMP_PAYLOAD_CYCLES
void lora_demod_pump_payload(void)
{
    (void)pump(PUMP_PAYLOAD);
}

uint32_t lora_demod_poll_payload_max(void)
{
    return dm.poll_payload_max;
}

LORA_IDLE_CODE void lora_demod_selftest_pump_payload(void)
{
    while (feed_pending())
        lora_demod_pump_feed();
    while (pump(PUMP_PAYLOAD)) {}
}
#endif
#endif

void lora_demod_finish(void)
{
    while (lora_demod_pump()) {}
#ifdef GLORA_AIR14
    air14_finish();
#endif
#if LORA_SPECTRAL_RX
    spectral_work.probe_count = 0;
#endif
    for (unsigned i = 0; i < RX_CANDIDATES; i++)
        RX_CONTEXTS[i].pending = 0;
}

/* Cycle costs on this CPU, for the budget model: fills LORA_STAT_WINDOW_CYC
 * and LORA_STAT_SAMPLE_CYC. Call between runs (it feeds junk into the ring). */
LORA_IDLE_CODE void lora_demod_bench(void)
{
    enum { NOISE_SAMPLES = 128 };
    uint8_t *noise = LORA_SCRATCH_BUFFER;
    for (unsigned i = 0; i < 2u * NOISE_SAMPLES; i++)
        noise[i] = (uint8_t)(i * 37u + 11u);

    rot_build(0.125f);
    uint32_t t = LORA_CPU_CYCLES();
    for (unsigned i = 0; i < 16u; i++)
        window(dm.ring[0], 0, RX_DOWN, i & 1u ? rx->rot : 0);
    dm.stat[LORA_STAT_WINDOW_CYC] = (LORA_CPU_CYCLES() - t) / 16u;

    t = LORA_CPU_CYCLES();
    feed(noise, NOISE_SAMPLES);
    dm.stat[LORA_STAT_SAMPLE_CYC] = (LORA_CPU_CYCLES() - t) / NOISE_SAMPLES;


#if LORA_FEED_PIE
    /* The vector FIR against the scalar loop: samples over the feed's whole
     * range (a sample is +-127 LSB in Q6, less what the DC estimate takes,
     * which may have the other sign), in the padding too, at every alignment
     * the history can have. Integer sums: any difference is a fault. */
    uint32_t sd = 0x12345678u, diff = 0;
    for (unsigned round = 0; round < 4u; round++) {
        for (unsigned i = 0; i < sizeof(dm.hist) / sizeof(dm.hist[0]); i++) {
            sd = sd * 1664525u + 1013904223u;
            int32_t vi = (int32_t)(sd % 32513u) - 16256;
            sd = sd * 1664525u + 1013904223u;
            int32_t vq = (int32_t)(sd % 32513u) - 16256;
            dm.hist[i] = (int32_t)((uint32_t)vi & 0xFFFFu) | (int32_t)((uint32_t)vq << 16);
        }
        for (unsigned p = 0; p < 32u; p++) {
            int32_t a1, b1, a2, b2;
            feed_fir_scalar(dm.hist + p + 32u, &a1, &b1);
            feed_fir_pie(dm.hist + p + 32u, &a2, &b2);
            diff += a1 != a2 || b1 != b2;
        }
    }
    dm.stat[LORA_STAT_FEED_DIFF] = diff;
#endif
}

#ifdef LORA_RX_MONITOR
int lora_demod_receiving(void)
{
    if (!dm.enabled)
        return 0;
#ifdef GLORA_AIR14
    if (dm.split && dm.require_crc && air14_busy())
        return 1;
#endif
    if (spectral_work.probe_count)
        return 1;
    for (unsigned i = 0; i < RX_CANDIDATES; ++i)
        if (RX_CONTEXTS[i].pending)
            return 1;
    return 0;
}

// Mean complex power of 128 chips in phase 0, in history units. Account for
// the optional 0.6 scale in the caller. The history may already have expired.
unsigned lora_demod_window_power(int packet)
{
#ifdef GLORA_AIR14
    if (packet && dm.split && dm.require_crc && air14_ready())
        return air14_packet_power();
#endif
    uint32_t end = packet ? candidate_end() - RX_N : dm.write_abs;
    if (end < 128 || (int32_t)(dm.write_abs - end) < 0 || !ring_holds(end - 128))
        return 0;
    int8_t scratch[256];
    const int8_t *samples = history_samples(dm.ring[0], end - 128, 128, scratch);
    unsigned sum = 0;
    for (unsigned i = 0; i < 256; i++)
        sum += samples[i] * samples[i];
    return sum;
}

#ifdef LORA_RX_NOISE_WINDOWS
// Same phase, chip count and scaling as lora_demod_window_power. Read after capture.
unsigned lora_demod_noise_windows(unsigned *out, unsigned capacity)
{
    unsigned n = 0;
    for (unsigned at = 0; at + 128 <= dm.write_abs && n < capacity; at += 128) {
        if (!ring_holds(at)) return 0;
        int8_t scratch[256];
        const int8_t *s = history_samples(dm.ring[0], at, 128, scratch);
        unsigned sum = 0;
        for (unsigned j = 0; j < 256; ++j) sum += s[j] * s[j];
        out[n++] = sum;
    }
    return n;
}
#endif
#endif

#ifdef GLORA_AIR14
void air14_publish(const uint8_t *data, unsigned n, unsigned start, unsigned phase, float snr, float bins,
                   float quality)
{
    if (n > LORA_DEM_MAX_PAYLOAD)
        return;
    lora_result *out = air14_push();
    if (!out)
        return;
    memset(out, 0, sizeof *out);
    memcpy(out->payload, data, n);
    out->len = n;
    out->flags = LORA_RESULT_HEADER_OK | LORA_RESULT_CRC_OK | ((phase & 3u) << 2);
    out->start_chip = start;
    out->snr_db_q2 = (int16_t)lora_lrintf(snr * 4.f);
    out->cfo_hz = (int32_t)lora_lrintf(bins * ((float)bandwidth_hz / RX_N));
    out->quality_q4 = (uint16_t)(quality * 16.f + .5f);
    dm.stat[LORA_STAT_DECODED]++;
    if (record_hook)
        record_hook(out, air14_count() - 1);
}
#endif
