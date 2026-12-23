/* SF7 PRE32. Own the residual search and its FFT scratch independently
 * of the running front end. Both advance on the application core. */
#include "lora_enc.h"
typedef struct {
    coherent scan;
    union {
        int16_t bins[24][256];
        pair aligned[256]; /* used only before the residual scan */
    };
    float norm[24];
    int16_t re[1024] __attribute__((aligned(16)));
    int16_t im[1024] __attribute__((aligned(16)));
    pair osc[256];
    float score[11];
    unsigned counters[10];
    unsigned stage, index, origin, frame, low, scan_at, limit;
    uint8_t syms[LORA_MAX_FRAME_SYMBOLS];
    int shift;
    job active, failed[8];
    unsigned failed_next;
    unsigned queue[8], head, tail;
} residual;
_Static_assert(sizeof(residual) + sizeof(coherent) + 31 <= SEARCH_BYTES, "SIC workspace exceeds reservation");
static residual *sc;
/* A symbol reference remains live through subtraction only. After the
 * last symbol the residual FFT takes ownership of the same internal RAM. */
static union {
    pair wave[256];
    struct {
        int16_t fft[256], bins[256];
        int8_t iq[256];
        float power[128];
    } scan;
} local_sic __attribute__((aligned(16)));
static void stream_reset(void)
{
    memset(sic_stats, 0, sizeof sic_stats);
    sc = NULL;
    if (!co)
        return;
    sc = (residual *)(((uintptr_t)(co + 1) + 15u) & ~(uintptr_t)15u);
    memset(sc, 0, sizeof *sc);
    memcpy(sc->scan.ref, co->ref, sizeof co->ref);
    memcpy(sc->scan.dechirp, co->dechirp, sizeof co->dechirp);
    sc->scan.residual_search = 1;
    bind_search(&sc->scan, sc->bins, sc->norm, local_sic.scan.power, (int8_t *)sc->re, (int8_t *)sc->im, cc_x,
                sc->counters);
    sic_stats[11] = sizeof *sc;
}
/* An earlier preamble outside the cancelled waveform is unchanged.
 * Reuse its synchronization instead of scanning the whole archive twice. */
static void stream_failed(const job *a)
{
    if (sc && !a->residual_job)
        sc->failed[sc->failed_next++ % 8] = *a;
}
/* A residual detection still needs a header search and a payload copy.
 * At the wide rate reserve one maximum SF7 frame of writer progress for
 * this handoff. Do not start a subtraction already inside that interval.
 * Units here are half chips, as in stream_work(). */
static unsigned sic_headroom(void)
{
    return history > NORMAL_HISTORY ? 9280u + 2u * (8u * 128u + BODY_CHIPS(7)) : 2048u;
}

static void repeat_overlaps(void)
{
    unsigned start = sample_chip(sc->origin);
    for (unsigned i = 0; i < 8; ++i) {
        job *j = &sc->failed[i];
        if (!j->rows)
            continue;
        if (archive_stats[4] - j->at >= history - sic_headroom() / 2 ||
            (int32_t)(start - j->at) >= (int32_t)(j->rows * 128)) {
            j->rows = 0;
            continue;
        }
        if ((int32_t)(start - j->at) < 0)
            continue;
        sic_offering = 1;
        air14_offer(j->at, j->freq, j->frac, j->quality, j->frame_start, j->phase, j->snr);
        sic_offering = 0;
        j->rows = 0;
    }
}
static void stream_submit(unsigned id)
{
    if (!sc)
        return;
    if (sc->tail - sc->head == 8) {
        sic_stats[3]++;
        return;
    }
    sc->queue[sc->tail++ % 8] = id;
    sic_stats[0]++;
    if (sc->tail - sc->head > sic_stats[8])
        sic_stats[8] = sc->tail - sc->head;
}
static void residual_offer(unsigned at, float f, float frac, float value, unsigned start, unsigned phase,
                           float snr)
{
    int delta = (int)(start - sample_chip(sc->origin));
    if (delta >= (int)sc->frame / 2 || delta <= -(int)((sc->origin - sc->low) / 2))
        return;
    sic_stats[4]++;
    sic_offering = 1;
    air14_offer(at, f, frac, value, start, phase, snr);
    sic_offering = 0;
}
static inline unsigned sample_index(unsigned at)
{
    unsigned age = 2 * archive_stats[4] - at;
    return (2 * write_pos + 2 * history - age) % (2 * history);
}
static void sic_transfer(unsigned at, unsigned n, int store)
{
    unsigned k = sample_index(at);
    unsigned part = 2 * history - k;
    if (part > n)
        part = n;
    int8_t *p = (int8_t *)archive;
    if (store) {
        memcpy(p + 2 * k, cc_x, 2 * part);
        if (part < n)
            memcpy(p, cc_x + 2 * part, 2 * (n - part));
    } else {
        memcpy(cc_x, p + 2 * k, 2 * part);
        if (part < n)
            memcpy(cc_x + 2 * part, p, 2 * (n - part));
    }
}
static int sic_round(float x) { return x > 126 ? 126 : x < -126 ? -126 : (int)(x + (x >= 0 ? .5f : -.5f)); }
/* A cyclic shift differs from the symbol
 * by a constant phase, absorbed by the complex least-squares coefficient. */
static void sic_ref(unsigned sym, int down)
{
    for (unsigned i = 0; i < 256; i++) {
        pair u = (sc->stage == 2 ? sc->aligned : co->dechirp)[(i + 2 * sym) & 255];
        if (!down)
            u.i = -u.i;
        local_sic.wave[i] = mul(u, sc->osc[i]);
    }
}
static pair sic_fit(const int8_t *x, unsigned n, unsigned stride)
{
    pair z = {0, 0};
    for (unsigned i = 0; i < n; i += stride) {
        pair w = local_sic.wave[i];
        float r = x[2 * i], im = x[2 * i + 1];
        z.r += r * w.r + im * w.i;
        z.i += im * w.r - r * w.i;
    }
    return ccscale(z, (float)stride / n);
}
static void sic_remove(int8_t *x, unsigned n)
{
    pair a = sic_fit(x, n, 1);
    for (unsigned i = 0; i < n; i++) {
        pair w = mul(a, local_sic.wave[i]);
        x[2 * i] = sic_round(x[2 * i] - w.r);
        x[2 * i + 1] = sic_round(x[2 * i + 1] - w.i);
    }
}
static void search_gap(void)
{
    if (!sc)
        return;
    sc->head = sc->tail = sc->stage = 0;
    memset(sc->failed, 0, sizeof sc->failed);
    co->busy = co->count = co->last = 0;
    co->next_value = co->value = 0;
    memset(cc_power, 0, sizeof cc_power);
}
/* A completed CRC queues a single subtraction. Only idle slots are used.
 * Wait until the final possible overlapping preamble has entered history. */
static int stream_work(void)
{
    unsigned now = 2 * archive_stats[4];
    if (!sc->stage) {
        if (sc->head == sc->tail)
            return 0;
        unsigned id = sc->queue[sc->head % 8];
        job *a = q->done + id % 32;
        unsigned origin = 2 * (a->at + a->shift - 4640);
        unsigned frame = 9280 + 256 * a->rows;
        const unsigned lookback = 9280 + 2048;
        if ((!sic_wrapped && origin < 5) || q->next - id > 32 || !a->rows ||
            now - origin > 2 * history - lookback - 1024 - sic_headroom()) {
            sc->head++;
            sic_stats[3]++;
            return 1;
        }
        if ((int32_t)(now - origin - frame) < 8192)
            return 0;
        sc->head++;
        sc->active = *a;
        sc->origin = origin;
        sc->frame = frame;
        sc->low = (origin - lookback) & ~1023u;
        if (!sic_wrapped && sc->low > now)
            sc->low = 0;
        sc->limit = origin + frame + 8192;
        if (lora_frame_symbols_sf(q->delivered[id % 32], a->bytes, a->columns - 4, 1, 7, sc->syms,
                                  sizeof sc->syms) != a->rows) {
            sic_stats[3]++;
            return 1;
        }
        pair rot = phase((a->freq + a->shift) / 256.f), v = {1, 0};
        for (unsigned k = 0; k < 256; k++) {
            sc->osc[k] = v;
            v = mul(v, rot);
        }
        memset(sc->score, 0, sizeof sc->score);
        sc->index = 0;
        sc->stage = 1;
        return 1;
    }
    /* Finish an in-progress subtraction while the samples exist. Check
     * headroom again before spending idle time scanning the residual. */
    unsigned margin = sc->stage == 2 ? 2048u : sic_headroom();
    if (now - sc->low >= 2 * history - margin) {
        sc->stage = 0;
        sic_stats[3]++;
        return 1;
    }
    if (sc->stage == 1) {
        unsigned row = sc->index * sc->active.rows / 8;
        sic_ref(sc->syms[row], 0);
        sic_transfer(sc->origin + 9280 + row * 256 - 5, 266, 0);
        for (int d = 0; d < 11; d++)
            sc->score[d] += powc(sic_fit(cc_x + 2 * d, 256, 2));
        if (++sc->index == 8) {
            int best = 0;
            for (int d = 1; d < 11; d++)
                if (sc->score[d] > sc->score[best])
                    best = d;
            sc->shift = best - 5;
            /* Interpolate the peak between half-chip samples. Timing
             * error adds a linear phase ramp to a chirp. Its constant
             * part is absorbed into the symbol's fitted amplitude. */
            float delta = 0.f;
            if (best > 0 && best < 10) {
                float l = sc->score[best - 1], r = sc->score[best + 1];
                float curvature = (sc->score[best] - l) + (sc->score[best] - r);
                if (curvature > 0.f)
                    delta = .5f * (r - l) / curvature;
            }
            pair step = phase(delta / 512.f), rot = {1, 0};
            for (unsigned k = 0; k < 256; ++k) {
                sc->aligned[k] = mul(co->dechirp[k], rot);
                rot = mul(rot, step);
            }
            sc->stage = 2;
            sc->index = 0;
        }
        return 1;
    }
    if (sc->stage == 2) {
        unsigned i = sc->index++;
        unsigned at = sc->origin + sc->shift + (i < 37 ? i * 256 : 9280 + (i - 37) * 256);
        unsigned n = i == 36 ? 64 : 256;
        if (i == 0 || i >= 32)
            sic_ref(i == 32 ? 24 : i == 33 ? 32 : i >= 37 ? sc->syms[i - 37] : 0, i >= 34 && i <= 36);
        sic_transfer(at, n, 0);
        sic_remove(cc_x, n);
        sic_transfer(at, n, 1);
        if (sc->index == 37 + sc->active.rows) {
            repeat_overlaps();
            sc->scan_at = sc->low;
            sc->scan.next = sample_chip(sc->low);
            sc->scan.count = sc->scan.last = sc->scan.busy = 0;
            sc->scan.next_value = sc->scan.value = 0;
            memset(local_sic.scan.power, 0, sizeof local_sic.scan.power);
            sc->stage = 3;
            sic_stats[1]++;
        }
        return 1;
    }
    if (sc->stage == 3) {
        unsigned at = sc->scan_at;
        unsigned idx = sample_index(at) / 2;
        air14_residual_fft(archive + idx, local_sic.scan.iq, local_sic.scan.fft, local_sic.scan.bins);
        search_bins(&sc->scan, sample_chip(at), local_sic.scan.bins);
        sc->scan_at += 256;
        if ((int)(sc->limit - sc->scan_at) < 256)
            sc->stage = 4;
        return 1;
    }
    if (!sc->scan.busy || !ccwork(&sc->scan)) {
        sc->stage = 0;
        sic_stats[2]++;
    }
    return 1;
}
static int stream_idle(void)
{
    if (!sc || (!sc->stage && sc->head == sc->tail))
        return 0;
    unsigned t = NOW();
    int w = stream_work();
    unsigned dt = NOW() - t;
    sic_stats[6] += dt;
    if (dt > sic_stats[7])
        sic_stats[7] = dt;
    return w;
}
