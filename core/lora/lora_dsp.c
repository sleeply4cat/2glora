/*
 * Chip-rate front end of the receiver (see lora_dsp.h).
 */
#include "lora_dsp.h"

#include <math.h>
#include <string.h>


#if LORA_RUNTIME_SF
#define DSP_N (dsp->n)
#else
#define DSP_N LORA_N
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* Audit switch: 1 rotates the window by conj(rot) instead of rot - the sign
 * the C port once had wrong (docs/AUDIT.md). */
#ifndef LORA_ROT_CONJ
#define LORA_ROT_CONJ 0
#endif

/*
 * The decimation FIR. The reference design is scipy firwin(17, 0.44): its
 * transition band (55..62.5 kHz) notches a chirp sweeping near the band edge,
 * which biases the parabolic estimates - the audit tries designs whose cutoff
 * sits at or above the decimated Nyquist instead (LORA_FIR_ALT, docs/AUDIT.md).
 */
#ifndef LORA_FIR_ALT
#define LORA_FIR_ALT 0
#endif

#if LORA_FIR_ALT == 1 /* firwin(17, 0.50), sum|taps| 1.325 */
static const float firwin_taps[LORA_DEC_TAPS] = {
    0.0f,          -0.005239181f, 0.0f,          0.023211102f,  0.0f,
    -0.076105846f, 0.0f,          0.307698779f,  0.500870293f,  0.307698779f,
    0.0f,          -0.076105846f, 0.0f,          0.023211102f,  0.0f,
    -0.005239181f, 0.0f
};
#elif LORA_FIR_ALT == 2 /* firwin(21, 0.50), sum|taps| 1.392; needs LORA_DEC_TAPS 21 */
static const float firwin_taps[LORA_DEC_TAPS] = {
    0.0f,          0.003619161f,  0.0f,          -0.012238250f, 0.0f,
    0.034315551f,  0.0f,          -0.085829253f, 0.0f,          0.310583062f,
    0.499099459f,  0.310583062f,  0.0f,          -0.085829253f, 0.0f,
    0.034315551f,  0.0f,          -0.012238250f, 0.0f,          0.003619161f,
    0.0f
};
#elif LORA_FIR_ALT == 3 /* firwin(17, 0.46), sum|taps| 1.391 */
static const float firwin_taps[LORA_DEC_TAPS] = {
    -0.002697443f, -0.003346012f, 0.007826862f,  0.018814343f,  -0.020777815f,
    -0.070897715f, 0.034373234f,  0.305860450f,  0.461688191f,  0.305860450f,
    0.034373234f,  -0.070897715f, -0.020777815f, 0.018814343f,  0.007826862f,
    -0.003346012f, -0.002697443f
};
#elif LORA_FIR_ALT == 4 /* experiment: no filter, the samples as they arrive */
static const float firwin_taps[LORA_DEC_TAPS] = {
    0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f
};
#else /* 0: scipy.signal.firwin(17, 0.44), the reference design, exact */
static const float firwin_taps[LORA_DEC_TAPS] = {
    -0.003187622f, -0.001305091f, 0.010342690f,  0.013665758f,  -0.029516292f,
    -0.064364805f, 0.050867533f,  0.302749594f,  0.441496470f,  0.302749594f,
    0.050867533f,  -0.064364805f, -0.029516292f, 0.013665758f,  0.010342690f,
    -0.001305091f, -0.003187622f
};
#if LORA_FIR_ALT != 0
#error "unknown LORA_FIR_ALT"
#endif
#endif

/* Audit switch: 1 uses libm cosf/sinf instead of the series (docs/AUDIT.md). */
#ifndef LORA_TRIG_LIBM
#define LORA_TRIG_LIBM 0
#endif

#if LORA_TRIG_LIBM
void lora_cossin(float rad, float *co, float *si)
{
    *co = cosf(rad);
    *si = sinf(rad);
}
#else
/*
 * The angle is halved until it is below 0.3 rad, evaluated there by series up
 * to the 7th power (remainder < 2e-8) and doubled back with the double-angle
 * formulas. Rounding of the squarings dominates: |error| < 1e-6 rad.
 */
void lora_cossin(float rad, float *co, float *si)
{
    float sign = rad < 0 ? -1.0f : 1.0f;
    float a = fabsf(rad), c, s;
    unsigned k = 0;
    while (a > 0.3f) {
        a *= 0.5f;
        k++;
    }
    float d2 = a * a;
    c = 1.0f + d2 * (-0.5f + d2 * (1.0f / 24.0f + d2 * (-1.0f / 720.0f + d2 / 40320.0f)));
    s = a * (1.0f + d2 * (-1.0f / 6.0f + d2 * (1.0f / 120.0f + d2 * (-1.0f / 5040.0f + d2 / 362880.0f))));
    while (k--) {
        float t = c * c - s * s;
        s = 2.0f * c * s;
        c = t;
    }
    *co = c;
    *si = s * sign;
}
#endif

#if LORA_FFT_FIXED
/*
 * The dechirped window in integers (LORA_FFT_FIXED): the arithmetic a
 * vector-unit kernel would do, in portable C, so that its cost in sensitivity
 * can be measured on the host first.
 *  - dechirp: the int8 sample by the Q15 reference gives a 32-bit product,
 *    rounded to 2^LORA_FFT_GAIN_BITS times the sample; with a rotation the
 *    same multiply once more, which keeps the scale;
 *  - FFT: the radix-2 decimation-in-time of lora_fft128() with every butterfly
 *    halving its outputs (no overflow to guard against; a tone comes out with
 *    gain 1), rounding half up, the twiddles +1 and -j done without a multiply;
 *  - LORA_FFT_FIXED 2 rounds to 16 bits after every stage (and saturates), 1
 *    only at the halving.
 * mag comes out on the float window's scale. The reference and rotation
 * tables are quantised here on the fly; a build for the chip would hold them
 * in Q15 instead (the rotation is rebuilt for every fractional offset).
 */
#define Q15_ONE 32767
#if LORA_FFT_FIXED == 2
typedef int16_t fft_t;
#else
typedef int32_t fft_t;
#endif

/* (a + 2^(s-1)) >> s, negative a included: an arithmetic shift, half rounds up */
static inline int32_t q_shr(int32_t a, unsigned s)
{
    return (int32_t)(((int64_t)a + (1LL << (s - 1))) >> s);
}

/* v * 32767 to the nearest multiple of 2^shift */
static inline int16_t q15_of(float v, unsigned shift)
{
    long m = lora_lrintf(v * (float)Q15_ONE / (float)(1u << shift)), r = m >= 0 ? m << shift : -((-m) << shift);
    if (r > Q15_ONE)
        r = Q15_ONE;
    else if (r < -Q15_ONE)
        r = -Q15_ONE;
    return (int16_t)r;
}

static inline fft_t fft_store(int32_t a)
{
#if LORA_FFT_FIXED == 2
    if (a > Q15_ONE)
        a = Q15_ONE;
    else if (a < -Q15_ONE - 1)
        a = -Q15_ONE - 1;
#endif
    return (fft_t)a;
}

/* one dechirped sample n of the window, in integers */
static inline void dechirp_q(const int8_t *xs, unsigned index, const int16_t *qref, const int16_t *qrot,
                             unsigned n, fft_t *pr, fft_t *pi)
{
    int32_t xr = xs[(size_t)(index + n) * 2], xi = xs[(size_t)(index + n) * 2 + 1];
    int32_t rr = qref[2 * n], ri = qref[2 * n + 1];
    int32_t ar = xr * rr - xi * ri, ai = xr * ri + xi * rr;
    ar = q_shr(ar, 15 - LORA_FFT_GAIN_BITS);
    ai = q_shr(ai, 15 - LORA_FFT_GAIN_BITS);
    if (qrot) {
        int32_t cr = qrot[2 * n], ci = qrot[2 * n + 1];
#if LORA_ROT_CONJ
        ci = -ci;
#endif
        int32_t tr = cr * ar - ci * ai;
        ai = q_shr(cr * ai + ci * ar, 15);
        ar = q_shr(tr, 15);
    }
    *pr = fft_store(ar);
    *pi = fft_store(ai);
}

#if LORA_FFT_AES3

#if LORA_RX_Q15
/* Fuse the float phase recurrence and the old cache fill. Round only
 * the product, exactly as in the two-pass path. */
void lora_dsp_build_rotation(const lora_dsp_t *dsp, float lam, int16_t *out)
{
    float ar = 1.0f, ai = 0.0f, sc, ss;
    lora_cossin(-2.0f * (float)M_PI * lam / DSP_N, &sc, &ss);
    for (unsigned n = 0; n < DSP_N; n++) {
        float rr = dsp->down[2 * n], ri = dsp->down[2 * n + 1];
        float ci = LORA_ROT_CONJ ? -ai : ai;
        out[2 * n] = q15_of(rr * ar - ri * ci, 0);
        out[2 * n + 1] = q15_of(rr * ci + ri * ar, 0);
        float t = ar * sc - ai * ss;
        ai = ai * sc + ar * ss;
        ar = t;
    }
}
#else
static void quantize_chirp(int16_t *out, const float *in, unsigned count)
{
    for (unsigned n = 0; n < 2u * count; ++n)
        out[n] = q15_of(in[n], 0);
}

void lora_dsp_cache_rotation(lora_dsp_t *dsp, const float *rotation, int16_t *q_rotation)
{
    /* All live rotated windows dechirp an up-chirp. Combine the two
     * unit phasors once per candidate so the window needs one multiply. */
    for (unsigned n = 0; n < DSP_N; ++n) {
        float rr = dsp->down[2 * n], ri = dsp->down[2 * n + 1];
        float cr = rotation[2 * n], ci = rotation[2 * n + 1];
#if LORA_ROT_CONJ
        ci = -ci;
#endif
        q_rotation[2 * n] = q15_of(rr * cr - ri * ci, 0);
        q_rotation[2 * n + 1] = q15_of(rr * ci + ri * cr, 0);
    }
    dsp->q_rotation = q_rotation;
    dsp->cached_rotation = rotation;
}
#endif

#if defined(__XTENSA__) && defined(LORA_ESP32)
extern void lora_fft128_aes3(int16_t *data, unsigned size, const int16_t *tw);
#else
/* The AES3 butterfly truncates both products before addition. The SIMD
 * kernel adds one LSB to the sum to undo the resulting downward bias. */
void lora_fft128_aes3(int16_t *data, unsigned size, const int16_t *tw)
{
    for (unsigned half = size / 2; half; half >>= 1) {
        for (unsigned start = 0, block = 0; start < size; start += 2 * half, ++block) {
            int32_t wr = tw[2 * block], wi = tw[2 * block + 1];
            for (unsigned n = start; n < start + half; ++n) {
                int16_t *a = data + 2 * n, *b = a + 2 * half;
                int32_t ar = (a[0] * Q15_ONE) >> 16, ai = (a[1] * Q15_ONE) >> 16;
                int32_t tr = (wr * b[0] + wi * b[1]) >> 16;
                int32_t ti = (wr * b[1] - wi * b[0]) >> 16;
                b[0] = fft_store(ar - tr);
                b[1] = fft_store(ai - ti);
                a[0] = fft_store((int32_t)fft_store(ar + tr) + 1);
                a[1] = fft_store((int32_t)fft_store(ai + ti) + 1);
            }
        }
    }
}
#endif

#ifdef LORA_DECHIRP_S3
extern void lora_dechirp_s3(int16_t *, const int8_t *, const int16_t *, unsigned);
#endif

#if LORA_RX_Q15
static unsigned aes3_window(const lora_dsp_t *dsp, const int8_t *xs, const int16_t *qref,
                            float *mag, int16_t *spectrum)
{
    _Alignas(16) int16_t iq[2 * LORA_STORAGE_N];
#ifdef LORA_DECHIRP_S3
    lora_dechirp_s3(iq, xs, qref, DSP_N);
#else
    for (unsigned n = 0; n < DSP_N; ++n)
        dechirp_q(xs, 0, qref, NULL, n, &iq[2 * n], &iq[2 * n + 1]);
#endif
#else
static unsigned aes3_window(const lora_dsp_t *dsp, const int8_t *xs, unsigned index,
                            const float *ref, const float *rot, float *mag, int16_t *spectrum)
{
    _Alignas(16) int16_t iq[2 * LORA_STORAGE_N];
    const int16_t *qref = NULL;
    if (ref == dsp->down)
        qref = rot ? (rot == dsp->cached_rotation ? dsp->q_rotation : NULL) : dsp->q_down;
    if (ref == dsp->up && !rot)
        qref = dsp->q_up;
    if (qref) {
        for (unsigned n = 0; n < DSP_N; ++n)
            dechirp_q(xs, index, qref, NULL, n, &iq[2 * n], &iq[2 * n + 1]);
    } else {
        /* Preserve custom-reference callers. The live demodulator always uses the cached tables. */
        int16_t ref_buf[2 * LORA_STORAGE_N], rot_buf[2 * LORA_STORAGE_N];
        quantize_chirp(ref_buf, ref, DSP_N);
        if (rot)
            quantize_chirp(rot_buf, rot, DSP_N);
        for (unsigned n = 0; n < DSP_N; ++n)
            dechirp_q(xs, index, ref_buf, rot ? rot_buf : NULL, n, &iq[2 * n], &iq[2 * n + 1]);
    }
#endif
    lora_fft128_aes3(iq, DSP_N, dsp->aes_tw);
    /* The input boost is 128, the FFT's cumulative attenuation is DSP_N.
     * Read the complex result in bit-reversed order while computing power. */
    unsigned peak = 0;
    uint32_t best_power = 0;
    for (unsigned k = 0; k < DSP_N; ++k) {
        unsigned i = dsp->fft_rev[k];
        int32_t re = iq[2 * i], im = iq[2 * i + 1];
        uint32_t power = (uint32_t)(re * re) + (uint32_t)(im * im);
        mag[k] = (float)power;
        if (spectrum) {
            spectrum[2u * k] = (int16_t)re;
            spectrum[2u * k + 1u] = (int16_t)im;
        }
        if (power > best_power) {
            peak = k;
            best_power = power;
        }
    }
    return peak;
}

void lora_chip_fft_bins(const lora_dsp_t *dsp, const int8_t *xs, int16_t *bins)
{
#ifdef LORA_DECHIRP_S3
    lora_dechirp_s3(bins, xs, dsp->q_down, DSP_N);
#else
    for (unsigned n = 0; n < DSP_N; ++n)
        dechirp_q(xs, 0, dsp->q_down, NULL, n, &bins[2u * n], &bins[2u * n + 1u]);
#endif
    lora_fft128_aes3(bins, DSP_N, dsp->aes_tw);
}

#ifdef LORA_DECHIRP_S3
extern void lora_dechirp_archive_s3(int16_t *, const unsigned *, const int16_t *, unsigned);

void lora_chip_fft_archive(const lora_dsp_t *dsp, const unsigned *src, int16_t *bins)
{
    lora_dechirp_archive_s3(bins, src, dsp->q_down, DSP_N);
    lora_fft128_aes3(bins, DSP_N, dsp->aes_tw);
}
#endif

#if !LORA_RX_Q15
unsigned lora_chip_spectrum_q15(const lora_dsp_t *dsp, const int8_t *xs, unsigned index,
                                 const float *ref, float *mag, int16_t *iq)
{
    return aes3_window(dsp, xs, index, ref, NULL, mag, iq);
}
#endif

#endif

#if !LORA_FFT_AES3 || defined(LORA_FFT_BENCH)
/* re and im arrive in bit-reversed order; tw holds the 64 twiddles as re, im */
static void fft_q(fft_t *re, fft_t *im, const int16_t (*tw)[2])
{
    for (unsigned len = 2; len <= LORA_FFTN; len <<= 1) {
        unsigned half = len >> 1, step = LORA_FFTN / len;
        for (unsigned i = 0; i < LORA_FFTN; i += len) {
            for (unsigned k = 0; k < half; k++) {
                int32_t ar = re[i + k], ai = im[i + k], br = re[i + k + half], bi = im[i + k + half], vr, vi;
                if (k == 0) {
                    vr = br;
                    vi = bi;
                } else if (2 * k == half) { /* the twiddle is -j */
                    vr = bi;
                    vi = -br;
                } else {
                    int32_t wr = tw[k * step][0], wi = tw[k * step][1];
                    vr = q_shr(br * wr - bi * wi, 15);
                    vi = q_shr(br * wi + bi * wr, 15);
                }
                re[i + k] = fft_store((ar + vr + 1) >> 1);
                im[i + k] = fft_store((ai + vi + 1) >> 1);
                re[i + k + half] = fft_store((ar - vr + 1) >> 1);
                im[i + k + half] = fft_store((ai - vi + 1) >> 1);
            }
        }
    }
}
#endif /* scalar Q15 FFT */
#endif /* LORA_FFT_FIXED */

#if LORA_FFT_PIE && defined(__XTENSA__) && defined(LORA_ESP32)
/*
 * The 128-point FFT on the vector unit (see lora_dsp.h): the integer
 * window's arithmetic, every pass halving, so nothing can overflow.
 * Decimation in frequency, pass p joining values 64 >> (p - 1) apart with
 * one twiddle for the whole block of twice that distance - the schedule
 * esp-dsp's FFTs use - so a group of four consecutive values lies in one
 * block up to the fifth pass and meets its partners at the same lane of
 * another register. The vector unit has eight 128-bit registers, q0..q7:
 * q0..q3 hold the values, q4 the twiddle, q5 a product and q6 0x7fff in
 * every lane (a multiply by it halves); q7 is left alone. A butterfly group
 * is five instructions per four butterflies: lo/2, the twiddle by hi in the
 * lower and in the upper half (ee.cmul.s16, conj(w) * x), then the
 * difference and the sum. The multiplies keep the high half of the product
 * - shifted by the shift-amount register, 16 here - and drop the rest, so
 * where q_shr() rounds half up this truncates towards minus infinity: the
 * outputs differ from fft_q()'s by a few LSB.
 * The first three passes go through memory (eight values and their partners
 * at a time), the fourth and the fifth run on sixteen values in registers,
 * and the last two load their partners lane by lane: a 64-bit load takes the
 * low or the high half of a register (values two apart), and ee.vunzip.32
 * gathers the even words of two registers into one and the odd words into
 * the other (neighbours); ee.vzip.32 undoes it.
 */
/* a butterfly group: lo/2, the twiddle by hi in the lower and in the upper half
 * (ee.cmul.s16, conj(w) * x), the difference and the sum */
#define PIE_PAIR_BT(l, h, w) "ee.vmul.s16 q" #l ", q" #l ", q6\n"                                 \
    "ee.cmul.s16 q5, q" #w ", q" #h ", 2\n ee.cmul.s16 q5, q" #w ", q" #h ", 3\n"                 \
    "ee.vsubs.s16 q" #h ", q" #l ", q5\n ee.vadds.s16 q" #l ", q" #l ", q5\n"
#define PIE_PAIR_NOP(l, h, w) "ee.vmul.s16 q" #l ", q" #l ", q6\n"                                \
    "ee.cmul.s16 q5, q" #w ", q" #h ", 2\n nop\n ee.cmul.s16 q5, q" #w ", q" #h ", 3\n"          \
    "ee.vsubs.s16 q" #h ", q" #l ", q5\n ee.vadds.s16 q" #l ", q" #l ", q5\n"
#if LORA_FFT_PIE_GAP
#define PIE_PAIR(l, h, w) PIE_PAIR_NOP(l, h, w)
#else
#define PIE_PAIR(l, h, w) PIE_PAIR_BT(l, h, w)
#endif

/* Eight values at lo and their partners at hi, one twiddle for all */
static inline __attribute__((always_inline)) void pie_bfly2(const int16_t *lo, const int16_t *hi, const int16_t *tw)
{
    const int16_t *l = lo, *h = hi, *t = tw;
    unsigned sar;
    __asm__ volatile(
        "movi.n %[s], 16\n wsr.sar %[s]\n"
        "ee.vld.128.ip q0, %[l], 16\n ee.vld.128.ip q1, %[l], 0\n"
        "ee.vld.128.ip q2, %[h], 16\n ee.vld.128.ip q3, %[h], 0\n"
        "ee.vldbc.32.ip q4, %[t], 0\n"
        PIE_PAIR(0, 2, 4) PIE_PAIR(1, 3, 4)
        "ee.vst.128.ip q0, %[l], 16\n ee.vst.128.ip q1, %[l], 0\n"
        "ee.vst.128.ip q2, %[h], 16\n ee.vst.128.ip q3, %[h], 0\n"
        : [l] "+a"(l), [h] "+a"(h), [t] "+a"(t), [s] "=&a"(sar)
        :
        : "memory");
}

/* Sixteen values in registers through the fourth pass (eight apart: q0 with
 * q2, q1 with q3, the twiddle tw4) and the fifth (four apart: q0 with q1 at
 * tw5a, q2 with q3 at tw5b) */
static inline __attribute__((always_inline)) void pie_bfly45(const int16_t *p, const int16_t *tw4, const int16_t *tw5a,
                                                             const int16_t *tw5b)
{
    const int16_t *a = p, *t4 = tw4, *ta = tw5a, *tb = tw5b;
    unsigned sar;
    __asm__ volatile(
        "movi.n %[s], 16\n wsr.sar %[s]\n"
        "ee.vld.128.ip q0, %[a], 16\n ee.vld.128.ip q1, %[a], 16\n ee.vld.128.ip q2, %[a], 16\n ee.vld.128.ip q3, %[a], 16\n"
        "ee.vldbc.32.ip q4, %[t4], 0\n"
        PIE_PAIR(0, 2, 4) PIE_PAIR(1, 3, 4)
        "ee.vldbc.32.ip q4, %[ta], 0\n"
        PIE_PAIR(0, 1, 4)
        "ee.vldbc.32.ip q4, %[tb], 0\n"
        PIE_PAIR(2, 3, 4)
        "ee.vst.128.ip q0, %[a], 16\n ee.vst.128.ip q1, %[a], 16\n ee.vst.128.ip q2, %[a], 16\n ee.vst.128.ip q3, %[a], 16\n"
        : [a] "+a"(a), [t4] "+a"(t4), [ta] "+a"(ta), [tb] "+a"(tb), [s] "=&a"(sar)
        :
        : "memory");
}

/* Sixth pass, eight values: 0, 1, 4, 5 in q0 against 2, 3, 6, 7 in q2; the
 * lanes' twiddles come from w6 */
static inline __attribute__((always_inline)) void pie_bfly6(const int16_t *p, const int16_t *t6)
{
    const int16_t *a = p, *t = t6;
    unsigned sar;
    __asm__ volatile(
        "movi.n %[s], 16\n wsr.sar %[s]\n"
        "ee.vld.l.64.ip q0, %[a], 8\n ee.vld.l.64.ip q2, %[a], 8\n"
        "ee.vld.h.64.ip q0, %[a], 8\n ee.vld.h.64.ip q2, %[a], 8\n"
        "ee.vld.128.ip q4, %[t], 16\n"
        PIE_PAIR(0, 2, 4)
        "ee.vst.l.64.ip q0, %[a], 8\n ee.vst.l.64.ip q2, %[a], 8\n"
        "ee.vst.h.64.ip q0, %[a], 8\n ee.vst.h.64.ip q2, %[a], 8\n"
        : [a] "+a"(a), [t] "+a"(t), [s] "=&a"(sar)
        :
        : "memory");
}

/* Seventh pass, eight values: the even ones against the odd ones; the
 * twiddles are four consecutive table entries */
static inline __attribute__((always_inline)) void pie_bfly7(const int16_t *p, const int16_t *tw)
{
    const int16_t *a = p, *t = tw;
    unsigned sar;
    __asm__ volatile(
        "movi.n %[s], 16\n wsr.sar %[s]\n"
        "ee.vld.128.ip q0, %[a], 16\n ee.vld.128.ip q2, %[a], 16\n ee.vld.128.ip q4, %[t], 16\n"
        "ee.vunzip.32 q0, q2\n"
        PIE_PAIR(0, 2, 4)
        "ee.vzip.32 q0, q2\n"
        "ee.vst.128.ip q0, %[a], 16\n ee.vst.128.ip q2, %[a], 16\n"
        : [a] "+a"(a), [t] "+a"(t), [s] "=&a"(sar)
        :
        : "memory");
}

static unsigned pie_rev(unsigned v, unsigned bits)
{
    unsigned r = 0;
    for (unsigned b = 0; b < bits; b++)
        r = (r << 1) | ((v >> b) & 1u);
    return r;
}

LORA_IDLE_CODE void lora_fft128_pie_build_tables(int16_t *w, int16_t *w6)
{
    for (unsigned i = 0; i < LORA_N / 2u; i++) {
        unsigned r = pie_rev(i, 6u);
        float c, s;
        lora_cossin((float)(2.0 * M_PI) * (float)r / (float)LORA_N, &c, &s);
        w[2 * i] = (int16_t)lora_lrintf(32767.0f * c);
        w[2 * i + 1u] = (int16_t)lora_lrintf(32767.0f * s);
    }
    /* eight values j * 8 .. j * 8 + 7 are the blocks 2j and 2j + 1: q0's lanes
     * take the first twice and then the second twice */
    for (unsigned j = 0; j < LORA_N / 8u; j++)
        for (unsigned u = 0; u < 2u; u++)
            for (unsigned a = 0; a < 2u; a++) {
                int16_t t = w[2u * (2u * j + u) + a];
                w6[2u * (4u * j + 2u * u) + a] = t;
                w6[2u * (4u * j + 2u * u + 1u) + a] = t;
            }
}


/* the first `passes` passes, five standing for both of the fused ones (the
 * bench stops the kernel after each to see where it leaves the reference) */
static LORA_IDLE_CODE void pie_run(int16_t *d, const int16_t *w, const int16_t *w6, unsigned passes)
{
    int16_t half = 32767;
    __asm__ volatile("ee.vldbc.16.ip q6, %[h], 0" : : [h] "a"(&half) : "memory");
    if (passes < 1u)
        return;
    for (unsigned k = 0; k < 8u; k++) /* first pass: values 64 apart, the twiddle is 1 */
        pie_bfly2(d + 8u * k, d + 64u + 8u * k, w);
    if (passes < 2u)
        return;
    for (unsigned k = 0; k < 4u; k++) { /* second: 32 apart, two blocks */
        pie_bfly2(d + 8u * k, d + 32u + 8u * k, w);
        pie_bfly2(d + 64u + 8u * k, d + 96u + 8u * k, w + 2);
    }
    if (passes < 3u)
        return;
    for (unsigned b = 0; b < 4u; b++) { /* third: 16 apart, four blocks of 32 */
        pie_bfly2(d + 32u * b, d + 32u * b + 16u, w + 2u * b);
        pie_bfly2(d + 32u * b + 8u, d + 32u * b + 24u, w + 2u * b);
    }
    if (passes < 4u)
        return;
    for (unsigned b = 0; b < 8u; b++) /* fourth and fifth: block b of sixteen, its halves 2b and 2b + 1 */
        pie_bfly45(d + 16u * b, w + 2u * b, w + 4u * b, w + 4u * b + 2);
    if (passes < 5u) /* the fourth and the fifth are one block: five means both */
        return;
    for (unsigned j = 0; j < 16u; j++) { /* sixth: two apart; seventh: neighbours */
        pie_bfly6(d + 8u * j, w6 + 8u * j);
        if (passes < 7u)
            break;
        pie_bfly7(d + 8u * j, w + 8u * j);
    }
}

LORA_IDLE_CODE void lora_fft128_pie(int16_t *d, const int16_t *w, const int16_t *w6)
{
    pie_run(d, w, w6, 7u);
}
#endif

#if LORA_RUNTIME_SF
void lora_dsp_init_sf(lora_dsp_t *dsp, unsigned preamble, uint8_t sync_word, unsigned sf)
#else
void lora_dsp_init(lora_dsp_t *dsp, unsigned preamble, uint8_t sync_word)
#endif
{
    memset(dsp, 0, sizeof(*dsp));
#if LORA_RUNTIME_SF
    dsp->n = 1 << sf;
#endif
    dsp->preamble = preamble ? preamble : 8;
    dsp->sync_word = sync_word;
    memcpy(dsp->win, firwin_taps, sizeof(firwin_taps));
    for (unsigned n = 0; n < DSP_N; n++) {
        /* n^2/(2N) - n/2 = n(n - N)/N cycles; n(n - N) mod 2N is exact in
         * integers, so no angle accumulates or needs a remainder function */
        int nn = (int)n;
        int r = (nn * (nn - DSP_N)) & (2 * DSP_N - 1);
        if (r >= DSP_N)
            r -= 2 * DSP_N;
        float c, s;
        lora_cossin((float)(2.0 * M_PI) * (float)r / (2.0f * DSP_N), &c, &s);
#if LORA_RX_Q15
        dsp->q_up[2 * n] = dsp->q_down[2 * n] = q15_of(c, 0);
        dsp->q_up[2 * n + 1] = q15_of(s, 0);
        dsp->q_down[2 * n + 1] = q15_of(-s, 0);
#endif
#if LORA_FLOAT_TABLES
        dsp->up[2 * n] = c;
        dsp->up[2 * n + 1] = s;
#endif
        dsp->down[2 * n] = c;
        dsp->down[2 * n + 1] = -s;
    }
    unsigned bits = 0;
    for (unsigned t = DSP_N; t > 1; t >>= 1)
        bits++;
    for (unsigned i = 0; i < DSP_N; i++) {
        unsigned r = 0;
        for (unsigned b = 0; b < bits; b++)
            r |= ((i >> b) & 1u) << (bits - 1 - b);
        dsp->fft_rev[i] = (uint16_t)r;
    }
    for (unsigned k = 0; k < DSP_N / 2; k++) {
        float re, im;
        lora_cossin(-(float)(2.0 * M_PI) * (float)k / DSP_N, &re, &im);
#if LORA_FLOAT_TABLES
        dsp->fft_re[k] = re;
        dsp->fft_im[k] = im;
#endif
#if LORA_FFT_FIXED
        dsp->q_tw[k][0] = q15_of(re, 15 - LORA_FFT_TW_BITS);
        dsp->q_tw[k][1] = q15_of(im, 15 - LORA_FFT_TW_BITS);
#endif
#if LORA_FFT_AES3
        /* Bit reversal of the low log2(N)-1 bits is its own inverse. */
        unsigned i = dsp->fft_rev[k] >> 1;
        dsp->aes_tw[2 * i] = q15_of(re, 0);
        dsp->aes_tw[2 * i + 1] = q15_of(-im, 0);
#endif
    }
#if LORA_FFT_AES3 && !LORA_RX_Q15
    quantize_chirp(dsp->q_up, dsp->up, DSP_N);
    quantize_chirp(dsp->q_down, dsp->down, DSP_N);
#endif
}

#if LORA_RUNTIME_SF
void lora_dsp_init(lora_dsp_t *dsp, unsigned preamble, uint8_t sync_word)
{
    lora_dsp_init_sf(dsp, preamble, sync_word, LORA_SF);
}
#endif

/* decimation-in-time radix-2; rev holds the bit-reversed load order */
void lora_fft128(float *re, float *im, const float *tw_re, const float *tw_im,
                 const uint16_t *rev)
{
    for (unsigned i = 0; i < LORA_FFTN; i++) {
        unsigned j = rev[i];
        if (j > i) {
            float t;
            t = re[i];
            re[i] = re[j];
            re[j] = t;
            t = im[i];
            im[i] = im[j];
            im[j] = t;
        }
    }
    for (unsigned len = 2; len <= LORA_FFTN; len <<= 1) {
        unsigned half = len >> 1, step = LORA_FFTN / len;
        for (unsigned i = 0; i < LORA_FFTN; i += len) {
            for (unsigned k = 0; k < half; k++) {
                float wr = tw_re[k * step], wi = tw_im[k * step];
                float ur = re[i + k], ui = im[i + k];
                float xr = re[i + k + half], xi = im[i + k + half];
                float vr = xr * wr - xi * wi;
                float vi = xr * wi + xi * wr;
                re[i + k] = ur + vr;
                im[i + k] = ui + vi;
                re[i + k + half] = ur - vr;
                im[i + k + half] = ui - vi;
            }
        }
    }
}

/* one dechirped sample n of the window */
static inline void dechirp(const int8_t *xs, unsigned index, const float *ref, const float *rot, unsigned n,
                           float *pr, float *pi)
{
    float xr = (float)xs[(size_t)(index + n) * 2];
    float xi = (float)xs[(size_t)(index + n) * 2 + 1];
    float rr = ref[2 * n], ri = ref[2 * n + 1];
    float wr = xr * rr - xi * ri;
    float wi = xr * ri + xi * rr;
    if (rot) {
#if LORA_ROT_CONJ
        /* the old wrong sign: a tone at bin b moves to b + lam */
        float cr = rot[2 * n], ci = -rot[2 * n + 1];
#else
        /* w * rot: a tone at bin b moves to b - lam */
        float cr = rot[2 * n], ci = rot[2 * n + 1];
#endif
        float tr = wr * cr - wi * ci;
        wi = wi * cr + wr * ci;
        wr = tr;
    }
    *pr = wr;
    *pi = wi;
}

#if LORA_RX_Q15
unsigned lora_chip_window_prepared(const lora_dsp_t *dsp, const int8_t *xs, const int16_t *chirp,
                                   float *mag, float *off, unsigned hint, int16_t *spectrum)
{
    unsigned k = aes3_window(dsp, xs, chirp, mag, spectrum);
#else
unsigned lora_chip_window_near(const lora_dsp_t *dsp, const int8_t *xs, unsigned index,
                               const float *ref, const float *rot, float *mag, float *off, unsigned hint)
{
#if LORA_FFT_AES3
    unsigned k = aes3_window(dsp, xs, index, ref, rot, mag, NULL);
#elif LORA_FFT_FIXED
    fft_t re[LORA_FFTN], im[LORA_FFTN];
    int16_t qref[2 * LORA_N], qrot[2 * LORA_N];
    for (unsigned n = 0; n < LORA_N; n++) {
        qref[2 * n] = q15_of(ref[2 * n], 0);
        qref[2 * n + 1] = q15_of(ref[2 * n + 1], 0);
        if (rot) {
            qrot[2 * n] = q15_of(rot[2 * n], 0);
            qrot[2 * n + 1] = q15_of(rot[2 * n + 1], 0);
        }
    }
    for (unsigned i = 0; i < LORA_FFTN; i++)
        dechirp_q(xs, index, qref, rot ? qrot : 0, dsp->fft_rev[i], &re[i], &im[i]);
    fft_q(re, im, dsp->q_tw);
    /* a tone of amplitude A: (A * 2^gain)^2 here, 128^2 * A^2 in the float window */
    const float scale = 16384.0f / (float)(1u << (2 * LORA_FFT_GAIN_BITS));
    unsigned k = 0;
    for (unsigned n = 0; n < LORA_FFTN; n++) {
        int32_t r = re[n], m = im[n];
        mag[n] = (float)((uint32_t)(r * r) + (uint32_t)(m * m)) * scale;
        if (mag[n] > mag[k])
            k = n;
    }
#else
    /* LORA_FFT_SHORT: the first 128/D samples only, the rest zero */
    const unsigned used = LORA_N / LORA_FFT_SHORT;
    float re[LORA_FFTN], im[LORA_FFTN];
    for (unsigned n = 0; n < used; n++)
        dechirp(xs, index, ref, rot, n, &re[n], &im[n]);
    for (unsigned n = used; n < LORA_FFTN; n++)
        re[n] = im[n] = 0.0f;
    lora_fft128(re, im, dsp->fft_re, dsp->fft_im, dsp->fft_rev);
    /* powers: every decision below is an order (argmax, median) or a ratio
     * under a root, so the 128 square roots of the magnitudes were the
     * dearest part of the window for nothing (on the ESP32-S3 sqrtf is a
     * software routine; a window went from 30151 cycles to - see AUDIT) */
    unsigned k = 0;
    for (unsigned n = 0; n < LORA_FFTN; n++) {
        mag[n] = re[n] * re[n] + im[n] * im[n];
        if (mag[n] > mag[k])
            k = n;
    }
#if LORA_FFT_PRUNE
    {
        /* The D aliased bins of a coarse bin hold what the 128/D-point
         * transform of every D-th sample gives, times D (Parseval); the best
         * coarse bins by that sum, then the best fine bin among theirs. */
        const unsigned m = LORA_N / LORA_FFT_PRUNE;
        float e[LORA_N / 2u];
        for (unsigned q = 0; q < m; q++)
            e[q] = 0.0f;
        for (unsigned n = 0; n < LORA_N; n++)
            e[n % m] += mag[n];
        unsigned any = 0;
        for (unsigned j = 0; j < LORA_FFT_PRUNE_KEEP && j < m; j++) {
            unsigned bq = 0;
            for (unsigned q = 1; q < m; q++)
                if (e[q] > e[bq])
                    bq = q;
            e[bq] = -1.0f;
            for (unsigned n = bq; n < LORA_N; n += m) {
                if (!any || mag[n] > mag[k]) {
                    k = n;
                    any = 1;
                }
            }
        }
    }
#endif
#endif
#endif
    if (hint < DSP_N) {
        k = hint;
        for (unsigned offset = DSP_N - 2u; offset <= DSP_N + 2u; offset++) {
            unsigned bin = (hint + offset) & (DSP_N - 1u);
            if (mag[bin] > mag[k])
                k = bin;
        }
    }
    if (off) {
        /* the tone at bin k, k + off: correlate each half of the window with
         * exp(-2j*pi*k*n/N); the second half's sum leads the first by
         * 2*pi*off*(N/2)/N = pi*off */
        float sc, ss;
        lora_cossin(-2.0f * (float)M_PI * (float)k / DSP_N, &sc, &ss);
        float cr = 1.0f, ci = 0.0f, r1 = 0.0f, i1 = 0.0f, r2 = 0.0f, i2 = 0.0f;
        const unsigned halves[2] = { DSP_N / 2u / LORA_FFT_SHORT, DSP_N / LORA_FFT_SHORT };
        for (unsigned n = 0; n < halves[1]; n++) {
            float wr, wi;
#if LORA_RX_Q15
            float xr = xs[2 * n], xi = xs[2 * n + 1];
            float rr = dsp->down[2 * n], ri = dsp->down[2 * n + 1];
            if (chirp == dsp->q_up)
                ri = -ri;
            wr = xr * rr - xi * ri;
            wi = xr * ri + xi * rr;
#else
            dechirp(xs, index, ref, rot, n, &wr, &wi);
#endif
            float qr = wr * cr - wi * ci, qi = wi * cr + wr * ci;
            if (n < halves[0]) {
                r1 += qr;
                i1 += qi;
            } else {
                r2 += qr;
                i2 += qi;
            }
            float t = cr * sc - ci * ss;
            ci = ci * sc + cr * ss;
            cr = t;
        }
        /* the halves lie D samples further apart per bin of offset */
        *off = atan2f(i2 * r1 - r2 * i1, r2 * r1 + i2 * i1) * 0.31830988f * (float)LORA_FFT_SHORT;
    }
    return k;
}

#if !LORA_RX_Q15
unsigned lora_chip_window(const lora_dsp_t *dsp, const int8_t *xs, unsigned index,
                          const float *ref, const float *rot, float *mag)
{
    return lora_chip_window_off(dsp, xs, index, ref, rot, mag, 0);
}

unsigned lora_chip_window_off(const lora_dsp_t *dsp, const int8_t *xs, unsigned index,
                              const float *ref, const float *rot, float *mag, float *off)
{
    return lora_chip_window_near(dsp, xs, index, ref, rot, mag, off, DSP_N);
}

#endif

/* median of 128 magnitudes (copy + shell sort) */
void lora_select(float *buf, unsigned lo, unsigned hi, unsigned k)
{
    /* Classic quickselect: after it, buf[k] is the k-th smallest of
     * [lo..hi] (0-based). Deterministic float compares. */
    while (lo < hi) {
        float pivot = buf[(lo + hi) >> 1];
        unsigned i = lo, j = hi;
        while (i <= j) {
            while (buf[i] < pivot)
                i++;
            while (buf[j] > pivot)
                j--;
            if (i <= j) {
                float t = buf[i];
                buf[i] = buf[j];
                buf[j] = t;
                i++;
                if (j == 0)
                    break;
                j--;
            }
        }
        if (k <= j)
            hi = j;
        else if (k >= i)
            lo = i;
        else
            break; /* k is inside the pivot run: buf[k] is final */
    }
}

float lora_median_power(const float *mag, unsigned count)
{
    /* Quickselect partitions the window at the lower middle rank.
     * The upper middle rank is the minimum of the right partition. */
    float buf[LORA_STORAGE_N];
    memcpy(buf, mag, count * sizeof(*buf));
    const unsigned mid = count / 2;
    lora_select(buf, 0, count - 1, mid - 1);
    float upper = buf[mid];
    for (unsigned i = mid + 1; i < count; ++i)
        if (buf[i] < upper)
            upper = buf[i];
    return 0.5f * (buf[mid - 1] + upper);
}

/*
 * Log-parabolic peak position, corrected for the estimator's own bias. The
 * demodulator's windows have no amplitude taper, so a tone between bins
 * follows the Dirichlet kernel and the plain log-parabolic read sits up to
 * 0.17 bins toward the nearest integer bin (zero at 0 and 0.5). Uncorrected,
 * a lambda of 3/8 read as 0.21 leaves symbol rounds on the flip boundary -
 * CRC-quiet frames then fail (docs/AUDIT.md). The table is the measured
 * inverse: read value m -> true fractional position d, linear in between,
 * mirrored on the other side of the bin.
 */
static const float parab_m[9] = { 0.0f, 0.011f, 0.030f, 0.057f, 0.094f, 0.145f, 0.218f, 0.326f, 0.5f };
static const float parab_d[9] = { 0.0f, 0.0625f, 0.125f, 0.1875f, 0.25f, 0.3125f, 0.375f, 0.4375f, 0.5f };

float lora_peak_position(const float *mag, unsigned k, unsigned count)
{
    float a = logf(mag[(k + count - 1) & (count - 1u)] + 1e-12f);
    float b = logf(mag[k] + 1e-12f);
    float c = logf(mag[(k + 1) & (count - 1u)] + 1e-12f);
    float d = a - 2.0f * b + c;
    float pos = (float)k + (d != 0.0f ? 0.5f * (a - c) / d : 0.0f);
    int base = (int)lora_lrintf(pos);
    float frac = pos - (float)base;
    float af = fabsf(frac);
    for (unsigned i = 1; i < sizeof(parab_m) / sizeof(parab_m[0]); i++) {
        if (af <= parab_m[i]) {
            float t = (af - parab_m[i - 1]) / (parab_m[i] - parab_m[i - 1]);
            af = parab_d[i - 1] + t * (parab_d[i] - parab_d[i - 1]);
            break;
        }
    }
    return (float)base + (frac < 0.0f ? -af : af);
}

float lora_median128(const float *mag)
{
    return lora_median_power(mag, LORA_FFTN);
}

float lora_parabolic128(const float *mag, unsigned k)
{
    return lora_peak_position(mag, k, LORA_FFTN);
}

float lora_wrapf(float x, float n)
{
    return x - n * floorf(x / n + 0.5f);
}


