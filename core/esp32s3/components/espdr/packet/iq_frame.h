#pragma once
#include <stddef.h>
#include <stdint.h>

#ifndef GLORA_PREAMBLE
#define GLORA_PREAMBLE 32
#endif
enum { IQ_RATE = 40000000, IQ_LEAD = 16128 };

struct iq_profile {
    unsigned sf, bandwidth, coding;
};

struct iq_segment {
    uint32_t end, phase, increment, acceleration;
};

typedef void (*iq_emit)(void *, unsigned, const struct iq_segment *);

#ifdef __cplusplus
extern "C" {
#endif

int iq_profile_valid(const struct iq_profile *profile);
unsigned iq_frame_samples(const struct iq_profile *profile, unsigned length);
unsigned iq_build_frame(const struct iq_profile *profile, const uint8_t *payload,
                        unsigned length, iq_emit emit, void *context);
#ifdef __cplusplus
}
#endif
