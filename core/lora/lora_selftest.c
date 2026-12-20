/*
 * Self test of the demodulator (see lora_demod.h). The host runs the very
 * same function (host/test_selftest.c), so what passes here is what the
 * chip runs: frames from lora_synth.c, units of LORA_SYNTH_UNIT samples
 * through lora_demod_put()/lora_demod_pump().
 */
#include "lora_demod.h"
#include "lora_synth.h"

#include <string.h>

#include "lora_platform.h"

/* Frame t goes out at SNR SELFTEST_SNR_FIRST + t * SELFTEST_SNR_STEP dB
 * (payload 5..13 bytes, 4/5, CRC; CFO +-20 kHz; start anywhere in the first
 * 4.6 units) - well above the demodulator's threshold, see docs/AUDIT.md. */
#define SELFTEST_SNR_FIRST 8.0f
#define SELFTEST_SNR_STEP 0.25f
#define SELFTEST_SNR_STEPS 16u

static uint64_t rng_state;

static uint64_t rng(void)
{
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 7;
    rng_state ^= rng_state << 17;
    return rng_state;
}

struct selftest_run {
    unsigned sequence, guarded, burst_at, symbol_samples;
};

static LORA_IDLE_CODE void selftest_unit(const uint8_t *buf, unsigned samples, void *context)
{
    struct selftest_run *run = context;
    unsigned start = run->sequence * LORA_SYNTH_UNIT;
    if (run->burst_at && start + samples > run->burst_at && start < run->burst_at + run->symbol_samples) {
        uint8_t *damaged = LORA_SCRATCH_BUFFER; /* lora_demod_put copies the unit before pumping */
        memcpy(damaged, buf, 2u * samples);
        unsigned first = start < run->burst_at ? run->burst_at - start : 0u;
        unsigned end = run->burst_at + run->symbol_samples - start;
        if (end > samples)
            end = samples;
        for (unsigned i = 2u * first; i < 2u * end; i++)
            damaged[i] = (uint8_t)(rng() >> 32);
        buf = damaged;
    }
    lora_demod_put(run->sequence++, buf, samples);
#ifdef LORA_PUMP_PAYLOAD_CYCLES
    if (run->guarded)
        lora_demod_selftest_pump_payload();
#endif
    while (lora_demod_pump()) {}
}

LORA_IDLE_CODE unsigned lora_demod_selftest(unsigned n)
{
    unsigned long_frames = (n & LORA_SELFTEST_LONG) != 0;
    unsigned burst = (n & LORA_SELFTEST_BURST) != 0;
    n &= ~(LORA_SELFTEST_LONG | LORA_SELFTEST_BURST);
    if (long_frames && burst)
        return 0;
    if (n > 64u)
        n = 64u;
    if (n == 0u) {
        lora_demod_enable(0);
        return 0;
    }
    if (lora_demod_set(1u | (8u << 8) | (0x34u << 16)))
        return 0;
    lora_demod_set_budget(0u);
    rng_state = 88172645463325252ull;
    lora_demod_begin();
    lora_demod_bench();

#if LORA_RUNTIME_SF
    unsigned sf = lora_demod_sf();
#else
    unsigned sf = LORA_SF;
#endif
    unsigned chips = 1u << sf;
    unsigned passed = 0;
    for (unsigned t = 0; t < n; t++) {
        uint8_t payload[LORA_MAX_PAYLOAD];
        unsigned plen = long_frames ? LORA_MAX_PAYLOAD : 5u + t % 9u;
        for (unsigned i = 0; i < plen; i++)
            payload[i] = (uint8_t)(rng() >> 33);
        payload[plen - 1u] = (uint8_t)t;
        lora_synth_cfg cfg = {
            .preamble = 8u,
            .sync_word = 0x34u,
            .cr = long_frames ? (int)(1u + t % 4u) : 1,
            .has_crc = 1,
            .pad = 240u + (unsigned)(rng() % 900u),
            .frac = (float)(rng() % 4u) * 0.25f,
            .cfo_hz = (float)((int)(rng() % 40001u) - 20000),
            .snr_db = SELFTEST_SNR_FIRST + SELFTEST_SNR_STEP * (float)(t % SELFTEST_SNR_STEPS),
            .noise_rms = 40.0f,
            .dc_i = -20.0f - (float)(rng() % 20u), /* offsets the receiver shows */
            .dc_q = (float)(int)(rng() % 13u) - 6.0f,
        };
        lora_demod_begin();
        struct selftest_run run = { .guarded = long_frames, .symbol_samples = 2u * chips };
        if (burst) {
            cfg.noise_rms = 6.0f;
            /* At SF6 keep enough margin for the detector with half as many chips. */
            cfg.snr_db = sf == 6u ? 3.0f : -2.0f;
            /* The third symbol of the first CR 4/5 block. */
            run.burst_at = cfg.pad + 2u * (LORA_LEAD_CHIPS_SF(cfg.preamble, sf, chips) + 10u * chips);
        }
        if (!lora_synth_stream_sf(payload, plen, &cfg, sf, rng(), selftest_unit, &run))
            break;
        while (lora_demod_pump()) {}
        const lora_result *f = lora_demod_result(lora_demod_count() - 1u);
        int ok = f && (f->flags & 3u) == 3u && f->len == plen && memcmp(f->payload, payload, plen) == 0;
#ifdef LORA_PUMP_PAYLOAD_CYCLES
        if (run.guarded && lora_demod_poll_payload_max() > LORA_PUMP_PAYLOAD_CYCLES)
            ok = 0;
#endif
        if (ok)
            passed++;
    }
    lora_demod_enable(0);
    return passed;
}
