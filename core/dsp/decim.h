/*
 * Stage 1 of the narrowband decimator as a recursive CIC (Hogenauer).
 *
 * The filter is the one the vendor's dsp.c evaluates as a FIR: (1 + z^-1 + ... + z^-15)^N,
 * taken every 16 pairs, with N = DEC_N. In FIR form an output costs 16N multiply-adds per
 * channel; here a sample costs N adds per channel and an output N more, and the result is the
 * same integer: the register is 32 bits wide, the input 10 bits and the gain 2^(4N), so nothing
 * overflows in the final value and the integrators may wrap freely.
 *
 * The state is the running sum since some start; an output is exact (equal to the FIR over the
 * samples before it) once N blocks have passed since that start. dsp.c restarts the state at
 * every unit and begins N + 1 blocks before the first output it needs, so units stay
 * independent. With a zero start the first N blocks are the FIR over zero history, which is
 * what the first unit of a run means.
 *
 * The output is scaled to the gain of N = 4 (2^16), the scale the rest of dsp.c expects.
 * One source for the chip and the host (s3_dsp/host). Own code, outside the vendor's tree.
 */
#ifndef DECIM_H
#define DECIM_H

#include <stdint.h>

#ifndef DEC_N
#error "DEC_N = 2, 3 or 4 selects the order of the CIC"
#endif
#if DEC_N < 2 || DEC_N > 4
#error "DEC_N = 2, 3 or 4"
#endif

#define DEC_R 16u /* pairs per output */
#define DEC_SHIFT (4 * (4 - DEC_N)) /* brings the gain 2^(4N) to 2^16 */

typedef struct {
    uint32_t integ[2][DEC_N]; /* the running sums of I and of Q; they wrap, that is the arithmetic */
    uint32_t comb[2][DEC_N];  /* what each comb subtracted last time */
} dec_cic;

static inline void dec_cic_reset(dec_cic *s)
{
    for (unsigned c = 0; c < 2; c++)
        for (unsigned k = 0; k < DEC_N; k++)
            s->integ[c][k] = s->comb[c][k] = 0;
}

/* I is bits 0..9 and Q bits 10..19 of a capture word, two's complement. */
static inline int32_t dec_sx_i(uint32_t w) { return (int32_t)(w << 22) >> 22; }
static inline int32_t dec_sx_q(uint32_t w) { return (int32_t)(w << 12) >> 22; }

/*
 * One block of DEC_R words: integrates them and runs the combs once.
 * out[0], out[1] are the I and Q outputs before the vendor's shift of 11.
 */
static inline __attribute__((always_inline)) void dec_cic_block(dec_cic *s, const uint32_t *p, int32_t *out)
{
    uint32_t ii[DEC_N], qq[DEC_N];
    for (unsigned k = 0; k < DEC_N; k++) {
        ii[k] = s->integ[0][k];
        qq[k] = s->integ[1][k];
    }
    for (unsigned n = 0; n < DEC_R; n++) {
        const uint32_t w = p[n];
        uint32_t i = (uint32_t)dec_sx_i(w), q = (uint32_t)dec_sx_q(w);
        for (unsigned k = 0; k < DEC_N; k++) {
            i = ii[k] += i;
            q = qq[k] += q;
        }
    }
    for (unsigned k = 0; k < DEC_N; k++) {
        s->integ[0][k] = ii[k];
        s->integ[1][k] = qq[k];
    }
    for (unsigned c = 0; c < 2; c++) {
        uint32_t v = c ? qq[DEC_N - 1] : ii[DEC_N - 1];
        for (unsigned k = 0; k < DEC_N; k++) {
            const uint32_t d = v - s->comb[c][k];
            s->comb[c][k] = v;
            v = d;
        }
        out[c] = (int32_t)(DEC_SHIFT >= 0 ? v << DEC_SHIFT : v >> -DEC_SHIFT);
    }
}

#endif
