// Two subbands from the same 16 Msps ADC interval. The raw convention is LO - RF.
// Fs/4 mixers select 2666 and 2674 MHz inside the 2665 and 2675 MHz carriers.
#include "freqcal.h"
#include <math.h>
#include <complex.h>
#include <string.h>
#ifdef ESP_PLATFORM
#include "esp_attr.h"
#else
#ifndef IRAM_ATTR
#define IRAM_ATTR
#endif
#endif
#define TAU 6.283185307179586f
volatile bool fc_active;
unsigned fc_count;
static int32_t *bins;
#ifndef ESP8266
static struct {
    int i[17], q[17];
} delay[2];
static uint32_t even, odd;
static unsigned partial;

#endif
void fc_begin(void *buffer)
{
    bins = buffer;
    memset(buffer, 0, FC_BYTES);
#ifndef ESP8266
    memset(delay, 0, sizeof delay);
    partial = even = odd = fc_count = 0;
#endif
    fc_active = true;
}

#ifndef ESP8266
// Accumulate signed differences in two 16-bit fields. Each partial sum
// fits in +/-16368. Undo the borrow from the low half after subtraction.
static inline __attribute__((always_inline)) uint32_t pack(uint32_t v)
{
    v ^= 0x80200;
    return (v & 1023) | ((v & 0xffc00) << 6);
}
static inline __attribute__((always_inline)) int high(uint32_t v) { return (int16_t)((v + 32768u) >> 16); }
static inline __attribute__((always_inline)) void fold(unsigned ch, int i, int q, unsigned t)
{
    unsigned j = t % 17;
    int a = delay[ch].i[j], b = delay[ch].q[j];
    // 256 products per slot bin, bounded by 2 * 1024^2 * 256.
    i >>= 5;
    q >>= 5;
    int32_t *v = bins + 2 * (ch * 2000 + t / 32000 * 125 + t % 125);
    v[0] += i * a + q * b;
    v[1] += q * a - i * b;
    delay[ch].i[j] = i;
    delay[ch].q[j] = q;
}
void IRAM_ATTR fc_feed(const uint32_t *p, unsigned count)
{
#ifdef CONFIG_IDF_TARGET_ESP32C3
    // The C3 DMA always delivers complete 8192-word banks. Separate
    // the low field after summation to save shifts in the inner loop.
    for (unsigned t = fc_count; count >= 64 && t < FC_PAIRS; ++t, count -= 64) {
        uint32_t e = 0, o = 0, ei = 0, oi = 0;
#pragma GCC unroll 2
        for (int j = 0; j < 16; j++) {
            uint32_t a = (p[0] & 0xfffff) ^ 0x80200, b = (p[1] & 0xfffff) ^ 0x80200,
                     c = (p[2] & 0xfffff) ^ 0x80200, d = (p[3] & 0xfffff) ^ 0x80200;
            e += a - c;
            o += b - d;
            ei += (a & 1023) - (c & 1023);
            oi += (b & 1023) - (d & 1023);
            p += 4;
        }
        int a = (int)ei, b = (int)(e - ei) >> 10, c = (int)oi, d = (int)(o - oi) >> 10;
        fold(0, a + d, b - c, t);
        fold(1, a - d, b + c, t);
        fc_count = t + 1;
    }
#else
    uint32_t e = even, o = odd;
    unsigned n = partial, t = fc_count;
    while (count && t < FC_PAIRS) {
        if ((n & 3) || count < 4) {
            uint32_t x = pack(*p++);
            if (n & 2)
                x = -x;
            if (n & 1)
                o += x;
            else
                e += x;
            ++n;
            --count;
        } else {
            unsigned groups = count / 4;
            if (groups > (64 - n) / 4)
                groups = (64 - n) / 4;
            n += groups * 4;
            count -= groups * 4;
            do {
                e += pack(p[0]) - pack(p[2]);
                o += pack(p[1]) - pack(p[3]);
                p += 4;
            } while (--groups);
        }
        if (n == 64) {
            int a = (int16_t)e, b = high(e), c = (int16_t)o, d = high(o);
            fold(0, a + d, b - c, t);
            fold(1, a - d, b + c, t);
            ++t;
            e = o = n = 0;
        }
    }
    even = e;
    odd = o;
    partial = n;
    fc_count = t;
#endif
}
#endif
static float complex rotate(float turns) { return cosf(TAU * turns) + I * sinf(TAU * turns); }
static float energy(float complex x) { return crealf(x) * crealf(x) + cimagf(x) * cimagf(x); }

// 16 windows of 256 slots. ESP8266 groups by symbol phase directly.
// Runs after capture, outside the time-critical RX path.
static struct fc_result solve(const int32_t *data, int mhz, int offset)
{
    float complex y[10][16] = {0}, best[10] = {0};
    float total = 0, top = 0, timing = 0;
    for (int h = 0; h < 10; h++) {
        int k = h < 5 ? h - 5 : h - 4;
        for (int j = 0; j < FC_BINS; j++) {
            float complex w = rotate(-(FC_BINS == 125 ? 7.f : 1.f) * k * j / FC_BINS);
            for (int t = 0; t < 16; t++) {
                const int32_t *v = data + 2 * (FC_BINS * t + j);
                y[h][t] += w * (v[0] + I * v[1]);
            }
        }
        for (int t = 0; t < 16; t++)
            total += energy(y[h][t]);
    }
    // Coarse grid, then refine the same peak. Unit is 0.05 ppm.
    for (int pass = 0; pass < 2; pass++) {
        int center = (int)roundf(timing * 20.f);
        int radius = pass ? 10 : 700;
        for (int step = center - radius; step <= center + radius; step += pass ? 1 : 10) {
            if (step < -700 || step > 700)
                continue;
            float ppm = step * .05f, power = 0;
            float complex sums[10] = {0};
            for (int h = 0; h < 10; h++) {
                int k = h < 5 ? h - 5 : h - 4;
                float complex r = rotate(.014f * .128f * ppm * k), w = 1;
                for (int t = 0; t < 16; t++) {
                    sums[h] += w * y[h][t];
                    w *= r;
                }
                power += energy(sums[h]);
            }
            if (power > top) {
                timing = ppm;
                top = power;
                for (int h = 0; h < 10; h++)
                    best[h] = sums[h];
            }
        }
    }
    float ratio = total > 0 ? top / (16 * total) : 0;
    float complex peak = 0;
    for (int j = 0; j < 256; j++) {
        float complex z = 0;
        for (int h = 0; h < 10; h++)
            z += best[h] * rotate((h < 5 ? h - 5 : h - 4) * j / 256.f);
        if (energy(z) > energy(peak))
            peak = z;
    }
    // Subtract the digital channel's offset from the known OFDM raster.
    float phase = atan2f(cimagf(peak), crealf(peak)) * 15000.f / TAU - offset;
    float hz = phase + 15000.f * roundf((timing * mhz - phase) / 15000.f);
    return (struct fc_result){.ppb = (int)roundf(hz * 1000 / mhz),
                              .timing_ppb = (int)roundf(timing * 1000),
                              .quality = (int)roundf(ratio * 1000),
                              .valid = ratio >= .25f && fabsf(timing) < 35.f &&
                                       fabsf(timing * mhz - hz) <= 5000.f};
}
void fc_finish(struct fc_result result[2])
{
    fc_active = false;
    int offset = FC_BINS == 125 ? 5000 : 0;
    result[0] = solve(bins, 2665, -offset);
    result[1] = solve(bins + 32 * FC_BINS, 2675, offset);
}

#include <stdio.h>
#include <stdlib.h>

// Always derive the PLL centre from the nominal profile, including after a retune.
static int clock_ppb;
uint32_t fc_corrected(uint32_t nominal)
{
    int64_t divisor = 1000000000LL + clock_ppb;
    return ((int64_t)nominal * 1000000000 + divisor / 2) / divisor;
}

void fc_command(const glora_config *cfg, bool apply, char *reply)
{
    struct fc_result r[2] = {0};
    unsigned status = glora_freqcal(cfg, r);
    const char *reason = NULL;
    if (status)
        reason = status == 255 ? "restore" : "capture";
    else if (!r[0].valid || !r[1].valid)
        reason = "weak-reference";
    else if (abs(r[0].ppb - r[1].ppb) > 1000)
        reason = "disagreement";
    if (reason) {
        snprintf(reply, 128, "> freqcal FAIL reason=%s code=%u 2665_q=%d 2675_q=%d applied=no", reason,
                 status, r[0].quality, r[1].quality);
        return;
    }
    int ppb = (r[0].ppb + r[1].ppb) / 2;
    int error = ((int64_t)cfg->hz * ppb + (ppb < 0 ? -500000000 : 500000000)) / 1000000000;
    if (apply) {
        int old = clock_ppb;
        clock_ppb = ppb;
        if (!glora_configure(cfg, 0)) {
            clock_ppb = old;
            snprintf(reply, 128, "> freqcal FAIL reason=%s error=%+d Hz applied=no",
                     glora_configure(cfg, 0) ? "apply" : "restore", error);
            return;
        }
    }
    snprintf(reply, 128, "> freqcal OK 2665=%+d 2675=%+d ppb error=%+d Hz @ %lu Hz applied=%s", r[0].ppb,
             r[1].ppb, error, (unsigned long)cfg->hz, apply ? "yes" : "no");
}
