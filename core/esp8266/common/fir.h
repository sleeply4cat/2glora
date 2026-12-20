#pragma once
#include <stdint.h>

/* Symmetric real 19-tap half-band FIR, Q14, DC gain 1.
 * The centre tap consumes the other input phase. 32-sample replicated
 * history allows fixed offsets and no wrapping in the dot product. */
typedef struct {
    int16_t i[64], q[64];
    unsigned cursor;
} fir_state;

static inline __attribute__((always_inline)) int32_t fir_output(const int16_t *x)
{
    int32_t sum = 49 * (x[0] + x[18]) - 196 * (x[2] + x[16])
                + 550 * (x[4] + x[14]) - 1392 * (x[6] + x[12])
                + 5090 * (x[8] + x[10]) + 8182 * x[9];
    return (sum + 8192) >> 14;
}

static inline __attribute__((always_inline)) void fir_push(fir_state *h, int32_t i, int32_t q)
{
    unsigned p = (h->cursor - 1u) & 31u;
    h->cursor = p;
    h->i[p] = h->i[p+32] = i;
    h->q[p] = h->q[p+32] = q;
}
