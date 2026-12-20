/* Causal fractional sample clock correction at two samples per chip. */
#ifndef LORA_CLOCK_H
#define LORA_CLOCK_H

#include <stdint.h>

#define LORA_CLOCK_ONE (1u << 24)
#define LORA_CLOCK_LIMIT_TENTHS_PPM 1000

struct lora_clock {
    int16_t i[4], q[4];
    unsigned count;
    uint32_t phase;
};

static inline int16_t lora_clock_interpolate(const int16_t x[4], int32_t fraction)
{
    /* Catmull–Rom in Q12, evaluated between x[1] and x[2]. */
    const int32_t a = -x[0] + 3 * x[1] - 3 * x[2] + x[3];
    const int32_t b = 2 * x[0] - 5 * x[1] + 4 * x[2] - x[3];
    const int32_t c = x[2] - x[0];
    int32_t value = ((a * fraction + 2048) >> 12) + b;
    value = ((value * fraction + 2048) >> 12) + c;
    return (int16_t)(x[1] + ((value * fraction + 4096) >> 13));
}

#endif
