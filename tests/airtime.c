#include <assert.h>
#include <stdio.h>
#include "iq_frame.h"
#include "lora_enc.h"

static void track_end(void *context, unsigned index, const struct iq_segment *row)
{
    unsigned *last = context;
    if (!index) assert(row->end == IQ_LEAD);
    assert(row->end > *last);
    *last = row->end;
}

int main(void)
{
    const unsigned widths[] = {62500, 125000, 203125};
    uint8_t payload[LORA_MAX_PAYLOAD], symbols[LORA_MAX_FRAME_SYMBOLS];
    for (unsigned i = 0; i < sizeof payload; i++) payload[i] = (uint8_t)i;
    assert(glora_valid_frequency(2447000000u));
    assert(!glora_valid_frequency(2447000001u));
    assert(GLORA_PREAMBLE == 32);
    unsigned checked = 0;
    for (unsigned sf = 6; sf <= 8; sf++)
        for (unsigned cr = 5; cr <= 8; cr++)
            for (unsigned w = 0; w < sizeof widths / sizeof *widths; w++) {
                const unsigned bw = widths[w];
                const struct iq_profile p = {sf, bw, cr};
                assert(!iq_frame_samples(&p, 0) && !iq_frame_samples(&p, 256));
                for (unsigned n = 1; n <= sizeof payload; n++) {
                    unsigned count = lora_frame_symbols_sf(payload, n, cr - 4, 1, sf,
                                                           symbols, sizeof symbols);
                    assert(count);
                    unsigned chips = LORA_LEAD_CHIPS_SF(32, sf, 1u << sf) + (count << sf);
                    assert(glora_airtime_ms(sf, cr, bw, n) == (chips * 1000u + bw - 1) / bw);
                    unsigned end = 0;
                    assert(iq_build_frame(&p, payload, n, track_end, &end));
                    assert(end == iq_frame_samples(&p, n));
                    assert(end == IQ_LEAD + ((uint64_t)chips * IQ_RATE + bw - 1) / bw);
                    assert(iq_airtime_ms(&p, n) == (end + IQ_RATE/1000 - 1) / (IQ_RATE/1000));
                    checked++;
                }
            }
    printf("%u PHY and airtime cases passed\n", checked);
}
