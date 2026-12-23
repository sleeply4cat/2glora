/*
 * Chip-rate front end of the receiver, SF7 @ 125 kHz: reference chirps, the
 * 128-point FFT and the dechirped window both decoders start from.
 *
 * No libm trigonometry: angles come from lora_cossin(), a series with
 * double-angle steps (|error| < 1e-5 rad, checked by test_phy), which keeps
 * the firmware image small. LORA_TRIG_LIBM switches it to cosf/sinf.
 */
#ifndef LORA_DSP_H
#define LORA_DSP_H

#include <stdint.h>

#include "lora_phy.h"

#define LORA_FFTN LORA_N
/* Decimation FIR taps, 250 ksps to chip rate. The audit's 21-tap FIR design
 * (LORA_FIR_ALT 2) overrides this; the FIR itself stays looped over the taps. */
#ifndef LORA_DEC_TAPS
#define LORA_DEC_TAPS 17
#endif
/* The dechirped window in integers instead of floats (lora_dsp.c): the
 * arithmetic a vector-unit kernel would do, in portable C. 0 = the float
 * window; 1 = 32-bit data path; 2 = 16-bit storage after every stage. */
/* ESP32-S3 SIMD FFT-128; host builds use a C model of the same butterflies. */
#ifndef LORA_FFT_AES3
#define LORA_FFT_AES3 0
#endif

#ifndef LORA_FFT_FIXED
#define LORA_FFT_FIXED 0
#endif
/* Bits of the non-trivial twiddles (15 = Q15) and the gain 2^bits applied to
 * a dechirped sample before the FFT: the integer LSB is 2^-bits of a sample
 * LSB, so the rounding noise sits that far under a sample of size 1. */
#ifndef LORA_FFT_TW_BITS
#define LORA_FFT_TW_BITS 15
#endif
#ifndef LORA_FFT_GAIN_BITS
#define LORA_FFT_GAIN_BITS 7
#endif
/* Experiments on the number of bins (docs/FFT_2026-12-09.md, section 7), the
 * float window only. A bin is a symbol value, so fewer bins means one of:
 *  - LORA_FFT_SHORT = D: the window integrates over the first 128/D samples
 *    of the symbol only, as an FFT of 128/D bins would (the other samples are
 *    left at zero, so the 128-point transform interpolates); the symbol
 *    values stay, the noise per bin does not, the signal's share drops with D;
 *  - LORA_FFT_PRUNE = D, LORA_FFT_PRUNE_KEEP = c: all 128 samples, the
 *    energies of every D-th bin summed as D transforms of 128/D bins would
 *    give them, and the argmax taken over the fine bins of the c best of
 *    those coarse bins alone. */
#ifndef LORA_FFT_SHORT
#define LORA_FFT_SHORT 1
#endif
#ifndef LORA_FFT_PRUNE
#define LORA_FFT_PRUNE 0
#endif
#ifndef LORA_FFT_PRUNE_KEEP
#define LORA_FFT_PRUNE_KEEP 1
#endif
/* 1: the 128-point FFT on the ESP32-S3 vector unit, lora_fft128_pie() in
 * lora_dsp.c - the layout of esp-dsp's FFT (natural order in, the bin of
 * frequency k at the bit-reversed index, a halving per pass). 0: not built. */
#ifndef LORA_FFT_PIE
#define LORA_FFT_PIE 0
#endif
/* 1: one instruction between the two halves of a product in that kernel (the
 * second ee.cmul.s16 completes the register the first one wrote): back to back
 * the vector unit does not always deliver the lower half (lora_dsp.c). */
#ifndef LORA_FFT_PIE_GAP
#define LORA_FFT_PIE_GAP 1
#endif
#if LORA_FFT_AES3 && (LORA_FFT_FIXED != 2 || LORA_FFT_TW_BITS != 15 || LORA_FFT_GAIN_BITS != 7)
#error "LORA_FFT_AES3 requires the full-precision Q15 window with seven gain bits"
#endif
#if LORA_SF != 7 && (LORA_FFT_PIE || defined(LORA_FFT_BENCH))
#error "The experimental FFT kernels and bench require SF7"
#endif
#if (LORA_FFT_FIXED && (LORA_FFT_SHORT != 1 || LORA_FFT_PRUNE)) || (LORA_FFT_SHORT - 1) & LORA_FFT_SHORT || \
    LORA_N % LORA_FFT_SHORT || (LORA_FFT_PRUNE && ((LORA_N % LORA_FFT_PRUNE) || (LORA_FFT_PRUNE_KEEP < 1)))
#error "LORA_FFT_SHORT and LORA_FFT_PRUNE: powers of two dividing LORA_N, the float window only"
#endif

/* The streaming AES3 receiver can pass a prepared Q15 chirp directly.
 * Host reference decoders still need their independent float tables. */
#ifndef LORA_RX_Q15
#define LORA_RX_Q15 0
#endif
#if LORA_RX_Q15 && !LORA_FFT_AES3
#error "Prepared RX chirps require AES3"
#endif
#if !LORA_RX_Q15 || !defined(LORA_ESP32)
#define LORA_FLOAT_TABLES 1
#else
#define LORA_FLOAT_TABLES 0
#endif

typedef struct {
    float win[LORA_DEC_TAPS]; /* decimation FIR, see LORA_FIR_ALT in lora_dsp.c */
#if LORA_FLOAT_TABLES
    float up[2 * LORA_STORAGE_N];     /* base up-chirp, phase n^2/(2N) - n/2 cycles */
    float fft_re[LORA_STORAGE_N / 2], fft_im[LORA_STORAGE_N / 2];
#endif
    float down[2 * LORA_STORAGE_N]; /* also supplies the conjugate for fractional timing */
#if LORA_FFT_FIXED
    int16_t q_tw[LORA_STORAGE_N / 2][2]; /* the same twiddles in Q15, to LORA_FFT_TW_BITS */
#endif
#if LORA_FFT_AES3
    _Alignas(16) int16_t aes_tw[LORA_STORAGE_N]; /* positive-angle twiddles in bit-reversed order */
    int16_t q_up[2 * LORA_STORAGE_N], q_down[2 * LORA_STORAGE_N];
#if !LORA_RX_Q15
    const int16_t *q_rotation;
    const float *cached_rotation;
#endif
#endif
    uint16_t fft_rev[LORA_STORAGE_N];
    unsigned preamble;
#if LORA_RUNTIME_SF
    int n;
#endif
    uint8_t sync_word;
} lora_dsp_t;

#if LORA_RUNTIME_SF
void lora_dsp_init_sf(lora_dsp_t *dsp, unsigned preamble, uint8_t sync_word, unsigned sf);
#endif
void lora_dsp_init(lora_dsp_t *dsp, unsigned preamble, uint8_t sync_word);
#if LORA_FFT_AES3
#if LORA_RX_Q15
void lora_dsp_build_rotation(const lora_dsp_t *dsp, float lam, int16_t *out);
/* off is only requested for the unrotated up/down references. */
unsigned lora_chip_window_prepared(const lora_dsp_t *dsp, const int8_t *xs, const int16_t *chirp,
                                   float *mag, float *off, unsigned hint, int16_t *spectrum);
#else
/* Fold rotation into the downchirp and retain the result in caller-owned storage. */
void lora_dsp_cache_rotation(lora_dsp_t *dsp, const float *rotation, int16_t *q_rotation);
#endif
/* Acquisition FFT of one upchirp window, stored in bit-reversed order.
 * bins must be 16-byte aligned for the vector kernel. */
void lora_chip_fft_bins(const lora_dsp_t *dsp, const int8_t *xs, int16_t *bins);
#ifdef LORA_DECHIRP_S3
/* SF7 SIC: phase zero is in the low halfword of each archive word. */
void lora_chip_fft_archive(const lora_dsp_t *dsp, const unsigned *src, int16_t *bins);
#endif
#if !LORA_RX_Q15
/* One unrotated, dechirped spectrum. Both outputs are in natural bin order;
 * iq contains interleaved signed complex Q15 FFT values. */
unsigned lora_chip_spectrum_q15(const lora_dsp_t *dsp, const int8_t *xs, unsigned index,
                                 const float *ref, float *mag, int16_t *iq);
#endif
#endif

/* cos(rad) and sin(rad) for |rad| <= pi. */
void lora_cossin(float rad, float *co, float *si);

void lora_fft128(float *re, float *im, const float *tw_re, const float *tw_im,
                 const uint16_t *rev);

#if !LORA_RX_Q15
/* Dechirps the chip-rate window xs[index .. index + 128) with `ref`, rotates
 * the spectrum by `rot` (exp(-2j*pi*lam*n/N), or null: a tone at bin b moves
 * to b - lam), FFT-128, and fills mag[128] with the power spectrum |X[n]|^2
 * (a ratio of magnitudes is the square root of a ratio of these; the
 * logarithms lora_parabolic128 reads scale by two, which leaves its
 * position). Returns the argmax bin. */
unsigned lora_chip_window(const lora_dsp_t *dsp, const int8_t *xs, unsigned index,
                          const float *ref, const float *rot, float *mag);
/* Resolve a tracked tone within two bins of hint. A hint >= LORA_N selects the global peak. */
unsigned lora_chip_window_near(const lora_dsp_t *dsp, const int8_t *xs, unsigned index,
                               const float *ref, const float *rot, float *mag, float *off, unsigned hint);
/* The same window; *off, when not null, gets the tone's distance from its
 * argmax bin in bins, in (-1, 1], from the phase the dechirped tone at that
 * bin advances between the two halves of the window: pi * off. Amplitude dips
 * in the window take terms out of the two sums without bending the phase
 * line, so the estimate holds where the magnitude peak's shape does not. */
unsigned lora_chip_window_off(const lora_dsp_t *dsp, const int8_t *xs, unsigned index,
                              const float *ref, const float *rot, float *mag, float *off);

#endif
float lora_median_power(const float *mag, unsigned count);
float lora_peak_position(const float *mag, unsigned k, unsigned count);
float lora_median128(const float *mag);
/* Refined peak position (in bins) around bin k. */
float lora_parabolic128(const float *mag, unsigned k);
/* x wrapped into [-N/2, N/2). */
float lora_wrapf(float x, float n);
#if LORA_FFT_PIE && defined(__XTENSA__) && defined(LORA_ESP32)
/* FFT-128 of 128 complex int16 (re, im interleaved) in place on the vector
 * unit: natural order in, the bin of frequency k at the bit-reversed index
 * rev7(k), a halving at every pass (a full-scale input comes out full-scale).
 * w: 64 complex twiddles 32767 * exp(+2j*pi*rev6(i)/128); w6: the sixth
 * pass's twiddles by lane (lora_fft128_pie_build_tables). */
void lora_fft128_pie(int16_t *d, const int16_t *w, const int16_t *w6);
void lora_fft128_pie_build_tables(int16_t *w, int16_t *w6);
#endif

/* Rounds to the nearest integer (halves to even, like lrintf) without any
 * function call: the target's out-of-module float-arg calls misbehave in the
 * own-modem objects (bring-up finding, docs/AUDIT.md). The magnitudes here
 * stay well under 2^23, where this arithmetic is exact. */
static inline long lora_lrintf(float x)
{
    long r = (long)(x >= 0.0f ? x + 0.5f : x - 0.5f);
    float d = x - (float)r;
    if (d == 0.5f && (r & 1))
        r += 1;
    else if (d == -0.5f && (r & 1))
        r -= 1;
    return r;
}

#endif /* LORA_DSP_H */
