#pragma once
#include <stdint.h>
#include "bandwidth.h"

#define GLORA_MIN_HZ 2400000000u
#define GLORA_MAX_HZ 2485000000u
#define GLORA_GRID_HZ 1000u

static inline int glora_valid_frequency(uint32_t hz)
{
    return hz >= GLORA_MIN_HZ && hz <= GLORA_MAX_HZ && hz % GLORA_GRID_HZ == 0;
}

static inline int glora_valid_modulation(unsigned bw, unsigned sf, unsigned cr)
{
    return sf >= 6 && sf <= 8 && cr >= 5 && cr <= 8 &&
           (bw == NBLORA_BW_NARROW || bw == NBLORA_BW_DEFAULT || bw == NBLORA_BW_WIDE);
}
