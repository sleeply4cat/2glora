#pragma once
#include <stdint.h>
#include "bandwidth.h"

#define GLORA_MIN_HZ 2400000000u
#define GLORA_MAX_HZ 2485000000u
#define GLORA_GRID_HZ 1000u
#define GLORA_PREAMBLE 32u

// On-air duration, including the explicit header, CRC and SF6 extension.
static inline uint32_t glora_airtime_ms(unsigned sf, unsigned cr, unsigned bandwidth, unsigned size)
{
    unsigned header = sf == 6 ? 6 : sf - 2;
    unsigned blocks = (9 + 2 * size - header + sf - 1) / sf;
    unsigned quarters = 4 * (GLORA_PREAMBLE + 8 + blocks * cr) + (sf == 6 ? 25 : 17);
    unsigned divisor = 4 * bandwidth;
    return ((quarters << sf) * 1000u + divisor - 1) / divisor;
}

static inline int glora_valid_frequency(uint32_t hz)
{
    return hz >= GLORA_MIN_HZ && hz <= GLORA_MAX_HZ && hz % GLORA_GRID_HZ == 0;
}

static inline int glora_valid_modulation(unsigned bw, unsigned sf, unsigned cr)
{
    return sf >= 6 && sf <= 8 && cr >= 5 && cr <= 8 &&
           (bw == NBLORA_BW_NARROW || bw == NBLORA_BW_DEFAULT || bw == NBLORA_BW_WIDE);
}
