#include "iq_frame.h"

#include <math.h>
#include "lora_enc.h"
#include "radio_profile.h"

enum { PREAMBLE = GLORA_PREAMBLE, SYNC = 0x34, SFD_SYMBOLS = 5 };

int iq_profile_valid(const struct iq_profile *p)
{
    return p && glora_valid_modulation(p->bandwidth, p->sf, p->coding);
}

static unsigned sample_at(unsigned chips, unsigned bw)
{
    return (unsigned)(((uint64_t)chips * IQ_RATE + bw - 1u) / bw);
}

unsigned iq_frame_samples(const struct iq_profile *p, unsigned length)
{
    if (!iq_profile_valid(p) || !length || length > LORA_MAX_PAYLOAD)
        return 0;
    const unsigned nibbles = 5u + 2u * length + 4u;
    const unsigned after_header = nibbles - LORA_HEADER_ROWS(p->sf);
    const unsigned data = 8u + ((after_header + p->sf - 1u) / p->sf) * p->coding;
    const unsigned whole = PREAMBLE + SFD_SYMBOLS - 1u + (p->sf == 6 ? 2u : 0u) + data;
    const unsigned bins = 1u << p->sf;
    return IQ_LEAD + sample_at(whole * bins + bins / 4u, p->bandwidth);
}

unsigned iq_build_frame(const struct iq_profile *p, const uint8_t *payload,
                        unsigned length, iq_emit emit, void *context)
{
    if (!iq_frame_samples(p, length) || !payload || !emit)
        return 0;

    uint8_t data[LORA_MAX_FRAME_SYMBOLS];
    const unsigned data_count = lora_frame_symbols_sf(payload, length, p->coding - 4, 1,
                                                      p->sf, data, sizeof(data));
    if (!data_count)
        return 0;
    const unsigned data_start = PREAMBLE + SFD_SYMBOLS + (p->sf == 6 ? 2u : 0u);
    const unsigned bins = 1u << p->sf;
    const double step = (double)p->bandwidth / IQ_RATE;
    const double phase_unit = 4294967296.0;
    const double accel_unit = 281474976710656.0;

    struct iq_segment lead = { IQ_LEAD, 0, 0, 0 };
    emit(context, 0, &lead);
    unsigned count = 1, chip_start = 0;
    for (unsigned chirp = 0; chirp < data_start + data_count; ++chirp) {
        const int down = chirp >= PREAMBLE + 2u && chirp < PREAMBLE + SFD_SYMBOLS;
        const unsigned duration = chirp == PREAMBLE + SFD_SYMBOLS - 1u ? bins / 4u : bins;
        unsigned offset = 0;
        if (chirp == PREAMBLE)
            offset = (SYNC >> 4) << 3;
        else if (chirp == PREAMBLE + 1u)
            offset = (SYNC & 15u) << 3;
        else if (chirp >= data_start)
            offset = data[chirp - data_start];

        const unsigned begin = sample_at(chip_start, p->bandwidth);
        const unsigned end = sample_at(chip_start + duration, p->bandwidth);
        const unsigned split = offset ? sample_at(chip_start + bins - offset, p->bandwidth) : end;
        const double sign = down ? -1.0 : 1.0;
        const double accel = sign * step * step / bins;
        for (unsigned at = begin; at < end;) {
            const unsigned next = at < split ? split : end;
            const double c = at * step - chip_start;
            double phase = sign * (c * c / (2.0 * bins) - c / 2.0);
            double slope = sign * (c / bins - 0.5);
            if (!down) {
                const double crossed = c + offset - bins;
                slope += (double)offset / bins - (offset && at >= split);
                phase += offset * c / bins - (crossed > 0 ? crossed : 0);
            }
            if (chirp >= PREAMBLE + SFD_SYMBOLS)
                phase += 3.0 * bins / 32.0;
            struct iq_segment row = {
                next + IQ_LEAD,
                (uint32_t)llrint(phase * phase_unit),
                (uint32_t)llrint((slope * step + accel / 2.0) * phase_unit),
                (uint32_t)llrint(accel * accel_unit),
            };
            emit(context, count++, &row);
            at = next;
        }
        chip_start += duration;
    }
    return count;
}
