/*
 * Test-frame synthesizer (see lora_synth.h).
 */
#include "lora_synth.h"

#include <limits.h>
#include <math.h>

#include "lora_dsp.h"
#include "lora_enc.h"
#include "lora_platform.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

void lora_synth_levels(const lora_synth_cfg *cfg, float *amplitude, float *noise_rms)
{
    if (cfg->snr_db <= -120.0f) {
        *amplitude = 110.0f;
        *noise_rms = 0.0f;
        return;
    }
    float noise = cfg->noise_rms;
    float level = noise * 1.41421356f * expf(cfg->snr_db * 0.11512925f); /* sqrt(2) * 10^(dB/20) */
    /* the signal and its noise have to fit a byte: scale both down */
    if (level > 110.0f) {
        noise *= 110.0f / level;
        level = 110.0f;
    }
    *amplitude = level;
    *noise_rms = noise;
}

static uint64_t rng_next(uint64_t *state)
{
    uint64_t x = *state;
    x ^= x << 13;
    x ^= x >> 7;
    x ^= x << 17;
    *state = x;
    return x;
}

/* standard normal: 12 uniforms less 6, no libm */
static float rng_normal(uint64_t *state)
{
    float v = -6.0f;
    for (unsigned k = 0; k < 12u; k++)
        v += (float)((rng_next(state) >> 11) + 1u) * (1.0f / 9007199254740992.0f);
    return v;
}

static uint8_t quantize(float v)
{
    int q = (int)lora_lrintf(v);
    if (q > 127)
        q = 127;
    else if (q < -128)
        q = -128;
    return (uint8_t)(int8_t)q;
}

struct synth_output {
    uint8_t *buf;
    unsigned used, capacity;
    lora_synth_consumer consume;
    void *context;
    uint64_t rng;
    float noise;
};

static inline void write_sample(struct synth_output *out, uint8_t i, uint8_t q)
{
    if (out->noise > 0.0f) {
        i = quantize((float)(int8_t)i + rng_normal(&out->rng) * out->noise);
        q = quantize((float)(int8_t)q + rng_normal(&out->rng) * out->noise);
    }
    out->buf[2u * out->used] = i;
    out->buf[2u * out->used + 1u] = q;
    if (++out->used == out->capacity && out->consume) {
        out->consume(out->buf, out->used, out->context);
        out->used = 0;
    }
}

static LORA_IDLE_CODE unsigned synthesize(const uint8_t *payload, unsigned len, const lora_synth_cfg *cfg,
                                          unsigned sf, struct synth_output *out)
{
    if (sf < 6u || sf > 8u)
        return 0;
    unsigned n_chips = 1u << sf;
    uint8_t syms[LORA_MAX_FRAME_SYMBOLS];
    unsigned nsym = lora_frame_symbols_sf(payload, len, cfg->cr, cfg->has_crc, sf, syms, sizeof(syms));
    unsigned chips = LORA_LEAD_CHIPS_SF(cfg->preamble, sf, n_chips) + nsym * n_chips;
    const double pace = 1.0 + (double)cfg->drift; /* transmitter samples per receiver sample */
    const unsigned tail = 2u * n_chips;
    if (!nsym || cfg->pad > UINT_MAX - tail)
        return 0;
    unsigned signal_samples = 2u * chips;
    if (cfg->drift != 0.0f) {
        double span = (2.0 * chips - (double)cfg->frac) / pace;
        if (!(span > 0.0 && span <= UINT_MAX - cfg->pad - tail))
            return 0;
        signal_samples = (unsigned)ceil(span);
    }
    if (signal_samples > UINT_MAX - cfg->pad - tail)
        return 0;
    const unsigned samples = cfg->pad + signal_samples + tail;
    if (!out->consume && samples > out->capacity)
        return 0;

    float amplitude;
    lora_synth_levels(cfg, &amplitude, &out->noise);
    /* The offset is the receiver's, so it sits on the silence as well: the
     * receiver takes it from the stream's first samples and holds it, and an
     * offset that appears with the frame would be a DC step, which dechirps
     * into the whole band (2 dB at 30 LSB - docs/FFT_2026-12-09.md, section 6). */
    uint8_t dcr = quantize(cfg->dc_i), dcq = quantize(cfg->dc_q);
    for (unsigned i = 0; i < cfg->pad; i++)
        write_sample(out, dcr, dcq);

    /*
     * Every symbol is the ideal chirp evaluated at its sample instants, the
     * phase taken relative to the symbol start (n counts samples, two per
     * chip; an up-chirp of value s wraps n_w = 2*(N - s) samples in):
     *   up-chirp s: phi(n) = pi*n^2/(4N) + pi*(s/N - 1/2)*n - pi*(n - n_w)
     *                for n > n_w only the last term
     *   down-chirp: phi(n) = pi*n/2 - pi*n^2/(4N)
     * A symbol turns the carrier by a whole number of cycles whatever its
     * value (s, or 8 for the SFD's quarter), so symbols join seamlessly when
     * each one starts from phase zero; the carrier offset is its own rotator.
     * This is modem_py/phy.py's upchirp(), the signal the reference decoder
     * was designed for. A chirp assembled from per-chip frequency steps is a
     * different signal: its even and its odd samples sit at different tone
     * offsets, and only one decimation phase decodes it cleanly.
     */
    const float step = (float)M_PI / (4.0f * n_chips);
    float car_r = 1.0f, car_i = 0.0f, csc, css;
    lora_cossin(2.0f * (float)M_PI * cfg->cfo_hz / LORA_SYNTH_FS, &csc, &css);
    /* Sample the entire frame on the transmitter clock so the symbol
     * boundaries also move. Keep the nominal path's fractional phase at
     * the sample indices used by the on-chip self-test. */
    const unsigned lead = LORA_LEAD_CHIPS_SF(cfg->preamble, sf, n_chips);
    const unsigned down_start = (cfg->preamble + 2u) * n_chips;
    const unsigned extra_start = down_start + 2u * n_chips + n_chips / 4u;
    for (unsigned xi = 0; xi < signal_samples; xi++) {
        const double at = cfg->drift == 0.0f ? (double)xi : (double)xi * pace + (double)cfg->frac;
        unsigned c = (unsigned)(0.5 * at);
        unsigned sym = 0, origin = c - c % n_chips;
        int down = 0;
        if (c >= lead) {
            sym = syms[(c - lead) / n_chips];
            origin = c - (c - lead) % n_chips;
        } else if (c >= extra_start) {
            origin = c - (c - extra_start) % n_chips;
        } else if (c >= down_start) {
            down = 1;
        } else if (c >= cfg->preamble * n_chips) {
            sym = c / n_chips == cfg->preamble ? (cfg->sync_word & 0xF0u) >> 1
                                              : (cfg->sync_word & 0x0Fu) << 3;
        }
        float a = down ? -step : step;
        float b = down ? 0.5f * (float)M_PI : (float)M_PI * ((float)sym / n_chips - 0.5f);
        float nw = (float)(2u * (n_chips - sym));
        float n = cfg->drift == 0.0f ? (float)(xi - 2u * origin) + cfg->frac
                                    : (float)(at - 2u * origin);
        float phi = a * n * n + b * n;
        if (!down && n > nw)
            phi -= (float)M_PI * (n - nw);
        float qr, qi;
        lora_cossin(lora_wrapf(phi, 2.0f * (float)M_PI), &qr, &qi);
        float sr = amplitude * (qr * car_r - qi * car_i);
        float sq = amplitude * (qr * car_i + qi * car_r);
#if LORA_STREAM_CONJ
        sq = -sq; /* the receiver's LO - RF stream carries the mirror image */
#endif
        write_sample(out, quantize(sr + cfg->dc_i), quantize(sq + cfg->dc_q));
        float t = car_r * csc - car_i * css; /* then the carrier turns once per sample */
        car_i = car_r * css + car_i * csc;
        car_r = t;
        if ((xi & 15u) == 15u) { /* keep the carrier's rotator on the unit circle */
            float m2 = car_r * car_r + car_i * car_i;
            float g = 1.0f - 0.5f * (m2 - 1.0f);
            car_r *= g;
            car_i *= g;
        }
    }

    for (unsigned i = 0; i < 2u * n_chips; i++)
        write_sample(out, dcr, dcq);
    if (out->consume && out->used)
        out->consume(out->buf, out->used, out->context);
    return samples;
}

LORA_IDLE_CODE unsigned lora_synth_frame(const uint8_t *payload, unsigned len,
                                        const lora_synth_cfg *cfg, uint64_t seed, uint8_t *buf,
                                        unsigned max_samples)
{
    struct synth_output out = { .buf = buf, .capacity = max_samples, .rng = seed ? seed : 1u };
    return synthesize(payload, len, cfg, LORA_SF, &out);
}

LORA_IDLE_CODE unsigned lora_synth_stream_sf(const uint8_t *payload, unsigned len,
                                            const lora_synth_cfg *cfg, unsigned sf, uint64_t seed,
                                            lora_synth_consumer consume, void *context)
{
    uint8_t unit[2u * LORA_SYNTH_UNIT];
    struct synth_output out = {
        .buf = unit, .capacity = LORA_SYNTH_UNIT, .consume = consume,
        .context = context, .rng = seed ? seed : 1u,
    };
    return synthesize(payload, len, cfg, sf, &out);
}

LORA_IDLE_CODE unsigned lora_synth_stream(const uint8_t *payload, unsigned len,
                                         const lora_synth_cfg *cfg, uint64_t seed,
                                         lora_synth_consumer consume, void *context)
{
    return lora_synth_stream_sf(payload, len, cfg, LORA_SF, seed, consume, context);
}
