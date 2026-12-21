#pragma once
#include <stdint.h>

// token 256 is a downchirp and 257 is its quarter-symbol tail.
static inline __attribute__((always_inline)) unsigned
c3_ramp_step(const int16_t *ramp, unsigned n, unsigned token, unsigned chips,
             unsigned j, unsigned stride, int *record)
{
    unsigned p = token >= 256 ? n - 1 - j : (j + token) & (n - 1);
    unsigned span = chips - j;
    if (token < 256 && span > n - p) span = n - p;
    // A full bandwidth for one chip is one turn. If exactly
    // one chip straddles the seam, unwrap that chip by one
    // turn before averaging. This keeps both the symbol length
    // and the end phase without a one-chip PLL slot.
    unsigned run;
    if (stride > 1 && span == 1 && chips - j >= 3) {
        run = 3;
        *record = ramp[0];
    } else if (stride > 1 && chips - j == span + 1 && span <= 3) {
        run = span + 1;
        *record = (ramp[p+1] + ramp[n-1]) / 2;
    } else {
        if (stride > 1 && chips - j == span + 1) span -= 2;
        run = span < stride ? span : stride;
        if (stride > 1 && span == stride + 1) run = stride == 2 ? 3 : 2;
        unsigned last = token >= 256 ? p - (run - 1) : p + run - 1;
        *record = (ramp[p] + ramp[last]) / 2;
    }
    return run;
}
