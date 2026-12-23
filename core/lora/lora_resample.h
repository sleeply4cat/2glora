/* Streaming I/Q conversion to two samples per LoRa chip. */
#pragma once

#include <stdint.h>

#define LORA_RESAMPLE_TAPS 16u

struct lora_resampler {
    int16_t i[2u * LORA_RESAMPLE_TAPS] __attribute__((aligned(16)));
    int16_t q[2u * LORA_RESAMPLE_TAPS] __attribute__((aligned(16)));
    unsigned index, phase;
    uint32_t clock_phase;
    unsigned channel_filter;
};

/* Kaiser-windowed sinc (beta 5), cutoff 0.185/0.304 of the input rate.
 * Coefficients sum to unity in Q14 for every fractional phase. */
static const int16_t lora_taps_half[1][LORA_RESAMPLE_TAPS] __attribute__((aligned(16))) = {
    {17, 92, 26, -418, -715, 378, 3134, 5678, 5678, 3134, 378, -715, -418, 26, 92, 17},
};

#ifndef LORA_WIDE_INPUT_DIV3
#define LORA_WIDE_INPUT_DIV3 0
#endif
#if LORA_WIDE_INPUT_DIV3
#define LORA_WIDE_UP 39u
#define LORA_WIDE_DOWN 32u
#define LORA_WIDE_EXTRA 8u /* at most eight extra outputs per 32 input pairs */
/* SF7 standard acquisition at 203125 Hz. Combine the channel low-pass
 * and fractional delay at the input rate. Kaiser beta 5, Q14 unity DC,
 * cutoff 0.22 * 39/32 cycles/input, centre 7.5 - phase/13 samples. */
static const int16_t lora_taps_channel[13][LORA_RESAMPLE_TAPS] __attribute__((aligned(16))) = {
    {2, -96, 37, 463, -337, -1419, 1833, 7708, 7710, 1833, -1419, -337, 463, 37, -96, 2},
    {-2, -96, 68, 450, -451, -1349, 2270, 7986, 7398, 1410, -1463, -222, 468, 7, -95, 5},
    {-5, -94, 99, 430, -563, -1251, 2718, 8224, 7053, 1004, -1481, -109, 466, -23, -92, 8},
    {-8, -91, 129, 401, -671, -1125, 3174, 8425, 6679, 618, -1475, 2, 455, -52, -88, 11},
    {-12, -86, 157, 364, -773, -971, 3635, 8585, 6278, 254, -1446, 108, 438, -79, -82, 14},
    {-15, -79, 184, 320, -868, -788, 4097, 8698, 5855, -85, -1395, 209, 415, -104, -76, 16},
    {-18, -71, 209, 269, -953, -577, 4556, 8770, 5411, -398, -1325, 303, 385, -127, -68, 18},
    {-21, -62, 232, 210, -1027, -338, 5009, 8797, 4951, -682, -1237, 389, 350, -148, -59, 20},
    {-23, -51, 251, 146, -1088, -73, 5452, 8778, 4479, -937, -1133, 467, 310, -166, -49, 21},
    {-26, -39, 267, 76, -1135, 219, 5883, 8717, 3998, -1162, -1016, 534, 266, -181, -39, 22},
    {-27, -26, 279, 1, -1165, 536, 6296, 8605, 3513, -1354, -887, 591, 219, -192, -28, 23},
    {-29, -11, 287, -78, -1177, 875, 6689, 8452, 3026, -1515, -748, 638, 169, -201, -17, 24},
    {-30, 3, 290, -159, -1169, 1237, 7058, 8257, 2542, -1644, -603, 673, 117, -206, -5, 23},
};
static const int16_t lora_taps_wide[13][LORA_RESAMPLE_TAPS] __attribute__((aligned(16))) = {
    {25, -95, 187, -216, 11, 689, -2473, 10065, 10063, -2473, 689, 11, -216, 187, -95, 25},
    {23, -98, 216, -305, 199, 385, -2120, 11081, 8950, -2692, 946, -169, -121, 152, -88, 25},
    {21, -97, 236, -384, 387, 45, -1631, 11975, 7765, -2783, 1149, -334, -24, 111, -77, 25},
    {17, -92, 247, -449, 567, -321, -1009, 12731, 6537, -2755, 1295, -480, 71, 66, -64, 23},
    {13, -82, 247, -498, 732, -700, -260, 13325, 5291, -2617, 1379, -599, 160, 20, -48, 21},
    {8, -69, 237, -528, 874, -1077, 609, 13744, 4056, -2384, 1403, -690, 240, -26, -30, 17},
    {2, -53, 216, -535, 986, -1437, 1582, 13980, 2858, -2073, 1369, -750, 308, -70, -12, 13},
    {-4, -34, 185, -520, 1061, -1764, 2645, 14023, 1720, -1699, 1279, -776, 362, -110, 7, 9},
    {-9, -13, 145, -482, 1095, -2042, 3778, 13872, 666, -1281, 1141, -769, 399, -145, 25, 4},
    {-15, 10, 98, -421, 1083, -2255, 4960, 13532, -286, -838, 961, -731, 418, -173, 42, -1},
    {-20, 33, 44, -339, 1023, -2388, 6165, 13008, -1118, -387, 749, -663, 420, -194, 57, -6},
    {-24, 55, -15, -238, 913, -2428, 7369, 12312, -1817, 55, 514, -570, 405, -206, 69, -10},
    {-28, 76, -75, -121, 756, -2363, 8545, 11462, -2376, 470, 266, -455, 372, -209, 78, -14},
};
#else
#define LORA_WIDE_UP 13u
#define LORA_WIDE_DOWN 16u
#define LORA_WIDE_EXTRA 0u
static const int16_t lora_taps_wide[13][LORA_RESAMPLE_TAPS] __attribute__((aligned(16))) = {
    {25, -14, -208, 355, 350, -1615, 867, 8431, 8433, 867, -1615, 350, 355, -208, -14, 25},
    {26, -29, -193, 405, 231, -1664, 1377, 8828, 7988, 391, -1535, 456, 298, -219, 0, 24},
    {26, -43, -172, 449, 101, -1680, 1914, 9170, 7501, -50, -1429, 549, 238, -225, 13, 22},
    {26, -56, -147, 485, -37, -1660, 2474, 9456, 6974, -452, -1300, 627, 174, -227, 27, 20},
    {25, -68, -119, 512, -181, -1602, 3052, 9680, 6416, -811, -1151, 689, 108, -223, 39, 18},
    {23, -80, -87, 529, -329, -1505, 3643, 9842, 5831, -1125, -985, 734, 42, -215, 51, 15},
    {21, -90, -51, 535, -479, -1367, 4240, 9939, 5227, -1394, -807, 763, -23, -203, 61, 12},
    {19, -98, -14, 530, -626, -1186, 4838, 9971, 4608, -1616, -621, 775, -86, -187, 69, 8},
    {16, -105, 26, 513, -768, -964, 5431, 9933, 3983, -1790, -430, 771, -146, -167, 76, 5},
    {12, -110, 66, 484, -903, -698, 6012, 9830, 3358, -1918, -238, 751, -201, -144, 82, 1},
    {8, -112, 106, 443, -1026, -391, 6575, 9660, 2738, -1999, -49, 716, -251, -118, 86, -2},
    {4, -112, 146, 391, -1136, -44, 7115, 9427, 2131, -2035, 134, 667, -295, -91, 87, -5},
    {0, -110, 185, 327, -1227, 343, 7624, 9129, 1542, -2028, 308, 606, -332, -61, 87, -9},
};
#endif

/* Phase of the clock-trimmed polyphase output, in input samples (Q24). */
#define LORA_RESAMPLE_CLOCK_ONE (1u << 24)

static inline void lora_resampler_reset(struct lora_resampler *r)
{
    *r = (struct lora_resampler){0};
}

/* Leave room for subtracting the input DC mean in signed 16-bit history. */
static inline int16_t lora_input_limit(int32_t v)
{
    return v > 16383 ? 16383 : v < -16383 ? -16383 : (int16_t)v;
}

static inline int8_t lora_resample_clip(int32_t q14)
{
    int32_t v = (q14 + 8192) >> 14;
    if (v > 127)
        return 127;
    if (v < -128)
        return -128;
    return (int8_t)v;
}

static inline int32_t lora_resample_dot_c(const int16_t *data, const int16_t *taps)
{
    int32_t sum = 0;
    for (unsigned k = 0; k < LORA_RESAMPLE_TAPS; k++)
        sum += data[k] * taps[k];
    return sum;
}

static inline void lora_resample_pair(const int16_t *pi, const int16_t *pq, const int16_t *taps,
                                      int32_t *ri, int32_t *rq)
{
#ifdef __XTENSA__
    /* The duplicated sample history makes two vectors available at any
     * sample boundary. USAR aligns each channel and both share the taps. */
    int32_t i, q;
    __asm__ volatile(
        "ee.vld.128.ip q3, %[taps], 16\n"
        "ee.vld.128.ip q4, %[taps], 0\n"
#define RESAMPLE_DOT(data, sum) \
        "ee.ld.128.usar.ip q0, %[" #data "], 16\n" \
        "ee.vld.128.ip q1, %[" #data "], 16\n" \
        "ee.vld.128.ip q2, %[" #data "], 0\n" \
        "ee.src.q q0, q0, q1\n" \
        "ee.src.q q1, q1, q2\n" \
        "ee.zero.accx\n" \
        "ee.vmulas.s16.accx q0, q3\n" \
        "ee.vmulas.s16.accx q1, q4\n" \
        "ee.srs.accx %[" #sum "], %[zero], 0\n"
        RESAMPLE_DOT(pi, i)
        RESAMPLE_DOT(pq, q)
#undef RESAMPLE_DOT
        : [pi] "+&a"(pi), [pq] "+&a"(pq), [taps] "+&a"(taps), [i] "=&a"(i), [q] "=&a"(q)
        : [zero] "a"(0)
        : "memory");
    *ri = i;
    *rq = q;
#else
    *ri = lora_resample_dot_c(pi, taps);
    *rq = lora_resample_dot_c(pq, taps);
#endif
}

#if LORA_WIDE_INPUT_DIV3
/* Phase p emits at p and, for p < 7, also at p + 32. The next input
 * starts at (p - 7) mod 32. Each byte packs the two tap rows, low first. */
static const uint8_t wide_rows[32] = {
    0xa0, 0xb0, 0xb0, 0xb1, 0xc1, 0xc1, 0xc2, 2,
    2, 3, 3, 3, 4, 4, 4, 5, 5, 5, 6, 6, 6, 7, 7, 7,
    8, 8, 8, 9, 9, 9, 10, 10
};

#ifdef __XTENSA__
/* Two outputs from the same 16 samples. Keep the aligned histories in
 * q0:q1 and q2:q3 for both rows. Only the coefficients change. */
static inline void wide_pair2(const int16_t *pi, const int16_t *pq,
                              const int16_t *a, const int16_t *b, int8_t *dst)
{
    int i, q, ii, qq;
#define WIDE_HISTORY(p, x, y) \
    "ee.ld.128.usar.ip " x ", %[" #p "], 16\n" \
    "ee.vld.128.ip " y ", %[" #p "], 16\n" \
    "ee.vld.128.ip q4, %[" #p "], 0\n" \
    "ee.src.q " x ", " x ", " y "\n" \
    "ee.src.q " y ", " y ", q4\n"
#define WIDE_DOT(x, y, v) \
    "ee.zero.accx\n" \
    "ee.vmulas.s16.accx " x ", q4\n" \
    "ee.vmulas.s16.accx " y ", q5\n" \
    "rur.accx_0 %[" #v "]\n"
    __asm__ volatile(
        WIDE_HISTORY(pi, "q0", "q1")
        WIDE_HISTORY(pq, "q2", "q3")
        "ee.vld.128.ip q4, %[a], 16\n ee.vld.128.ip q5, %[a], 0\n"
        WIDE_DOT("q0", "q1", i) WIDE_DOT("q2", "q3", q)
        "ee.vld.128.ip q4, %[b], 16\n ee.vld.128.ip q5, %[b], 0\n"
        WIDE_DOT("q0", "q1", ii) WIDE_DOT("q2", "q3", qq)
        : [pi] "+&a"(pi), [pq] "+&a"(pq), [a] "+&a"(a), [b] "+a"(b),
          [i] "=&a"(i), [q] "=&a"(q), [ii] "=a"(ii), [qq] "=a"(qq)
        : : "memory");
#undef WIDE_DOT
#undef WIDE_HISTORY
    dst[0] = lora_resample_clip(i);
    dst[1] = lora_resample_clip(q);
    dst[2] = lora_resample_clip(ii);
    dst[3] = lora_resample_clip(qq);
}
#endif

/* A single fixed-rate transition produces one or two clipped IQ pairs.
 * The caller keeps the two indices local until it publishes the block. */
static inline __attribute__((always_inline)) unsigned resample_wide_one(
    struct lora_resampler *r, const int16_t (*table)[16], const int8_t *in,
    unsigned *index, unsigned *phase, int8_t *dst)
{
    unsigned p = (*index - 1) & 15;
    *index = p;
    int16_t *pi = r->i + p, *pq = r->q + p;
    pi[16] = pi[0] = in[0];
    pq[16] = pq[0] = in[1];
    unsigned rows = wide_rows[*phase];
    *phase = (*phase - 7) & 31;
#ifdef __XTENSA__
    if (rows >> 4) {
        wide_pair2(pi, pq, table[rows & 15], table[rows >> 4], dst);
        return 2;
    }
#endif
    int32_t i, q;
    lora_resample_pair(pi, pq, table[rows & 15], &i, &q);
    dst[0] = lora_resample_clip(i);
    dst[1] = lora_resample_clip(q);
#ifndef __XTENSA__
    if (rows >> 4) {
        lora_resample_pair(pi, pq, table[rows >> 4], &i, &q);
        dst[2] = lora_resample_clip(i);
        dst[3] = lora_resample_clip(q);
        return 2;
    }
#endif
    return 1;
}

static inline unsigned resample_wide_cs8(struct lora_resampler *r, const int8_t *in,
                                         unsigned n, int8_t *out)
{
    const int16_t (*table)[16] = r->channel_filter ? lora_taps_channel : lora_taps_wide;
    unsigned index = r->index, phase = r->phase;
    int8_t *dst = out;
    for (unsigned k = 0; k < n; ++k)
        dst += 2 * resample_wide_one(r, table, in + 2 * k, &index, &phase, dst);
    r->index = index;
    r->phase = phase;
    return (dst - out) / 2;
}
#endif

/* Input and output counts are complex pairs. A wide upsampling caller
 * supplies room for the additional output. Phase and history cross units. */
static inline __attribute__((always_inline)) unsigned lora_resample_block(
    struct lora_resampler *r, const uint8_t *in, unsigned n, uint8_t *out, int wide, int precise, uint32_t clock_step)
{
    const unsigned up = wide ? LORA_WIDE_UP : 1u;
    const unsigned down = wide ? LORA_WIDE_DOWN : 2u;
    const int16_t (*table)[LORA_RESAMPLE_TAPS] = wide ? lora_taps_wide : lora_taps_half;
#if LORA_WIDE_INPUT_DIV3
    if (wide && r->channel_filter)
        table = lora_taps_channel;
#endif
    const unsigned input_step = clock_step ? LORA_RESAMPLE_CLOCK_ONE : up;
    const unsigned output_step = clock_step ? clock_step : down;
    uint32_t phase = clock_step ? r->clock_phase : r->phase;
    unsigned index = r->index, produced = 0;
    for (unsigned sample = 0; sample < n; sample++) {
        index = (index - 1u) & (LORA_RESAMPLE_TAPS - 1u);
        int16_t i = precise ? ((const int16_t *)in)[2u * sample] : (int8_t)in[2u * sample];
        int16_t q = precise ? ((const int16_t *)in)[2u * sample + 1u] : (int8_t)in[2u * sample + 1u];
        r->i[index + LORA_RESAMPLE_TAPS] = r->i[index] = i;
        r->q[index + LORA_RESAMPLE_TAPS] = r->q[index] = q;
        while (phase < input_step) {
            /* For the untrimmed 39/32 grid, phase < 39. This multiply
             * gives floor(phase / 3) over the entire grid. */
            unsigned tap_phase = clock_step ? (phase * 13u) >> 24 :
                                 wide && LORA_WIDE_INPUT_DIV3 ? (phase * 43u) >> 7 : phase;
            const int16_t *taps = table[tap_phase];
            int32_t i, q;
            lora_resample_pair(r->i + index, r->q + index, taps, &i, &q);
            if (precise) {
                ((int16_t *)out)[2u * produced] = lora_input_limit((i + 8192) >> 14);
                ((int16_t *)out)[2u * produced + 1u] = lora_input_limit((q + 8192) >> 14);
            } else {
                out[2u * produced] = (uint8_t)lora_resample_clip(i);
                out[2u * produced + 1u] = (uint8_t)lora_resample_clip(q);
            }
            produced++;
            phase += output_step;
        }
        phase -= input_step;
    }
    if (clock_step)
        r->clock_phase = phase;
    else
        r->phase = phase;
    r->index = index;
    return produced;
}

static inline unsigned lora_resample(struct lora_resampler *r, const uint8_t *in,
                                     unsigned n, uint8_t *out, int wide)
{
#if LORA_WIDE_INPUT_DIV3
    if (wide)
        return resample_wide_cs8(r, (const int8_t *)in, n, (int8_t *)out);
#endif
    return lora_resample_block(r, in, n, out, wide, 0, 0);
}

/* Round to the input fixed-point format without a byte clamp. The buffers
 * may alias when downsampling or if an upsampling caller provides headroom. */
static inline unsigned lora_resample_precise(struct lora_resampler *r, const int16_t *in,
                                             unsigned n, int16_t *out, int wide)
{
    return lora_resample_block(r, (const uint8_t *)in, n, (uint8_t *)out, wide, 1, 0);
}

/* The wide profile already has a fractional-delay filter. Adjust its output
 * grid directly, without a second interpolation stage or extra FIR work. */
static inline unsigned lora_resample_wide_clock(struct lora_resampler *r, const uint8_t *in, unsigned n,
                                                 uint8_t *out, int precise, uint32_t step)
{
    return lora_resample_block(r, in, n, out, 1, precise, step);
}
