/* Stream the SDK CS8/CS16 formats through the split receiver, including acquisition. */
#include <stdio.h>
#include <assert.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "lora_demod.h"
#include "lora_enc.h"
#include "air14.h"

uint32_t lora_host_cycles, lora_host_cost_window, lora_host_cost_sample;
uint8_t lora_host_scratch[8192];
uint8_t lora_demod_ring_ram[LORA_DEM_RING_RAM_BYTES] __attribute__((aligned(16)));
int lora_agc_apply(unsigned selector)
{
    (void)selector;
    return 0;
}

static unsigned got, bad, len;
static uint8_t sent[255];
static void record(const lora_result *f, unsigned slot)
{
    (void)slot;
    if (f->len == len && (f->flags & 3) == 3 && !memcmp(f->payload, sent, len))
        got++;
    else
        bad++;
}
static unsigned state;
static unsigned rand32(void)
{
    state ^= state << 13;
    state ^= state >> 17;
    state ^= state << 5;
    return state;
}
static unsigned stat14(unsigned i)
{
    uint32_t v;
    assert(air14_stat(i, &v));
    return v;
}
int main(int argc, char **argv)
{
    const int noisy = (argc == 2 || argc == 3) && !strcmp(argv[1], "noise");
    const int drift = argc == 2 && !strcmp(argv[1], "drift");
    assert(argc == 1 || noisy || drift);
    double gain = 1;
    if (noisy && argc == 3) {
        char *end;
        double db = strtod(argv[2], &end);
        assert(end != argv[2] && !*end && isfinite(db) && db <= 0);
        gain = pow(10., db / 20.);
    }
    air14_init();
    assert(air14_ready());
    lora_demod_set_record_hook(record);
    unsigned sf, bw, cr, pre, seed;
    double offset, ppm;
    while (scanf("%u%u%u%u%u%u%lf%lf", &sf, &bw, &cr, &pre, &len, &seed, &offset, &ppm) == 8) {
        assert(sf == LORA_SF && len >= 1 && len <= sizeof sent && cr >= 1 && cr <= 4 && pre >= 4 &&
               pre <= 255);
        double hz_per_second = 0;
        if (drift) {
            int fields = scanf("%lf", &hz_per_second);
            assert(fields == 1);
        }
        state = seed;
        got = bad = 0;
        assert(!lora_demod_set_bandwidth(bw));
        lora_demod_set(3u | (pre << 8) | (0x34u << 16));
        lora_demod_set_budget(0);
        lora_demod_begin_split();
        for (unsigned i = 0; i < len; i++)
            sent[i] = rand32();
        uint8_t syms[LORA_MAX_FRAME_SYMBOLS];
        unsigned ns = lora_frame_symbols_sf(sent, len, cr, 1, sf, syms, sizeof syms);
        assert(ns);
        int n = 1 << sf, lead = LORA_LEAD_CHIPS_SF(pre, sf, n), start = 2200 + (rand32() % 512);
        double rate = (bw == 203125 ? 39. / 64 : bw / 250000.) * (1 + ppm * 1e-6);
        /* Complex white noise has two independent components. Set the
         * signal to 0 dB relative to the noise inside the LoRa bandwidth. */
        double sigma = 72, amp = noisy ? sigma * sqrt(2 * rate) * gain : 280;
        double timing = (rand32() % 1000) * .001;
        unsigned count = (unsigned)ceil((start + lead + ns * n + 10000) / rate / 256.);
        for (unsigned seq = 0; seq < count; seq++) {
            int16_t iq[512] = {0};
            for (unsigned k = 0; k < 256; k++) {
                double at = (seq * 256 + k) * rate - start + timing;
                if (at < 0 || at >= lead + ns * n)
                    continue;
                unsigned sym = 0;
                int down = 0;
                double x;
                if (at >= lead) {
                    int j = (int)(at - lead) / n;
                    sym = syms[j];
                    x = at - lead - j * n;
                } else if (at >= (pre + 4.25) * n) {
                    x = at - (pre + 4.25) * n;
                    x -= n * (int)(x / n);
                } else {
                    int j = (int)at / n;
                    x = at - j * n;
                    down = j >= (int)pre + 2;
                    if (j == (int)pre)
                        sym = 24;
                    if (j == (int)pre + 1)
                        sym = 32;
                }
                double phase = (down ? -1 : 1) * (x * x / (2. * n) - .5 * x + sym * x / n -
                                                  (x + sym > n ? x + sym - n : 0)) +
                               offset * at;
                if (drift)
                    phase += .5 * hz_per_second * at * at / (bw * (double)bw);
                iq[2 * k] = lrint(amp * cos(2 * M_PI * phase));
                iq[2 * k + 1] = lrint(-amp * sin(2 * M_PI * phase));
            }
            if (noisy) {
                for (unsigned i = 0; i < 512; i += 2) {
                    double r = sigma * sqrt(-2 * log((rand32() + 1.) / 4294967296.));
                    double angle = rand32() * (2 * M_PI / 4294967296.);
                    iq[i] += lrint(r * cos(angle));
                    iq[i + 1] += lrint(r * sin(angle));
                }
            }
            if (bw == 203125) {
                uint8_t raw[512];
                for (unsigned i = 0; i < 512; ++i)
                    raw[i] = (uint8_t)((iq[i] + 4) >> 3);
                lora_demod_put(seq, raw, 256);
            } else
                lora_demod_put_cs16(seq, (uint8_t *)iq, 256, 3);
            for (int j = 0; j < 16; j++)
                lora_demod_pump_feed();
            while (lora_demod_frontend_step(UINT32_MAX)) {
            }
            while (lora_demod_pump() || lora_demod_frontend_step(UINT32_MAX)) {
            }
            while (air14_idle()) {
            }
        }
        lora_demod_frontend_finish();
        lora_demod_finish();
        printf("%u %u %u %u %u %u %.6f %.3f %u %u %u %u %u %u %u %u %u %u %u %u %u\n", sf, bw, cr, pre, len,
               seed, offset, ppm, got, bad, lora_demod_stat(3), lora_demod_stat(4), lora_demod_stat(5),
               stat14(410), stat14(417), stat14(418), stat14(425), stat14(439), stat14(900), stat14(901),
               stat14(903));
        fflush(stdout);
    }
}
