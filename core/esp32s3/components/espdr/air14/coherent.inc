/* SF7 PRE32 acquisition. Carrier estimates select a demodulation basis for
 * this candidate only. All absolute positions are in chips unless noted. */
enum { CT = 24, CK = 3, CF = 48 };
typedef struct {
    float score, hz, delay;
} hypothesis;
typedef struct {
    pair ref[1024], fold[256], dechirp[256];

    unsigned make;

    float best[256], delay[256];
    unsigned residual_search, next, count, last, busy, anchor, row, index, h, slot;
    float frac, joint, value, winner, when, carrier;
    unsigned when_chip;
    unsigned next_anchor;
    float next_frac, next_joint, next_value;
    hypothesis top[CF];
    int16_t (*ring)[256];
    float *norm, *power;
    int8_t *re, *im, *x;
    unsigned *stats;
} coherent;
static void bind_search(coherent *c, int16_t ring[][256], float *norm, float *power, int8_t *re, int8_t *im,
                        int8_t *x, unsigned *stats)
{
    c->ring = ring;
    c->norm = norm;
    c->power = power;
    c->re = re;
    c->im = im;
    c->x = x;
    c->stats = stats;
}
/* Absolute two-sample times wrap twice per chip-counter period.
 * Reconstruct the chip index from the age relative to the write cursor. */
static unsigned sample_chip(unsigned at)
{
    unsigned age = 2 * archive_stats[4] - at;
    return archive_stats[4] - (age >> 1) - (age & 1);
}
static void residual_offer(unsigned, float, float, float, unsigned, unsigned, float);

/* Aligned 512-byte vectors. The largest unsigned magnitude is
 * 512 * 128 * 128 = 8388608, so the low word of ACCX is sufficient. */
/* A step owns this scratch until it returns. The SIC alignment pass
 * needs ten more complex samples than the 512-byte dot product. */
static int8_t cc_x[544] __attribute__((aligned(16)));
static inline int cc_dot512(const int8_t *a, const int8_t *b)
{
#ifdef ESP_PLATFORM
    int sum;
    __asm__ volatile("ee.zero.accx\n"
                     ".rept 32\n"
                     "ee.vld.128.ip q0, %[a], 16\n"
                     "ee.vld.128.ip q1, %[b], 16\n"
                     "ee.vmulas.s8.accx q0, q1\n"
                     ".endr\n"
                     "rur.accx_0 %[sum]\n"
                     : [a] "+&a"(a), [b] "+&a"(b), [sum] "=a"(sum)::"memory");
    return sum;
#else
    int sum = 0;
    for (int k = 0; k < 512; k++)
        sum += a[k] * b[k];
    return sum;
#endif
}
static void cc_test_dot(void)
{
    int xy = 0, xx = 0;
    for (int i = 0; i < 512; i++) {
        vectors.sf7.re[i] = (int8_t)(i * 37 + 13);
        cc_x[i] = (int8_t)(i * 11 + 99);
        xy += vectors.sf7.re[i] * cc_x[i];
        xx += cc_x[i] * cc_x[i];
    }
    if (cc_dot512(cc_x, vectors.sf7.re) != xy || cc_dot512(cc_x, cc_x) != xx)
        abort();
}

static coherent *co;
static int16_t cc_ring[CT][256];
static float cc_norm[CT];
static pair cc_tw[CT];
static inline pair cc_read(coherent *co, unsigned j, unsigned k)
{
    return (pair){co->ring[j][2 * k] * co->norm[j], co->ring[j][2 * k + 1] * co->norm[j]};
}
static float cc_power[128];
static unsigned cs[10];
unsigned air14_coherent_detections(void) { return cs[3]; }
static inline float powc(pair v) { return v.r * v.r + v.i * v.i; }
static inline pair ccadd(pair a, pair b) { return (pair){a.r + b.r, a.i + b.i}; }
static inline pair ccsub(pair a, pair b) { return (pair){a.r - b.r, a.i - b.i}; }
static inline pair ccscale(pair a, float b) { return (pair){a.r * b, a.i * b}; }
static void search_reset(void)
{
    memset(cs, 0, sizeof cs);
    coherent_profile = 0;
    co = NULL;
    stream_reset();
}
void air14_start_coherent(void)
{
    if (!air14_ready())
        return;
    if (sf != 7)
        abort();
    coherent_profile = 1;
    /* Reserve the top 64 KiB of the existing PSRAM arena only in this profile. */
    if (history > NORMAL_HISTORY)
        history -= SEARCH_BYTES / 4;
    pool = (int8_t *)(archive + history);
    archive_stats[3] = history * 4;
    co = (coherent *)(((uintptr_t)archive + ARENA_BYTES - SEARCH_BYTES + 15u) & ~(uintptr_t)15u);
    memset(co, 0, sizeof *co);
    bind_search(co, cc_ring, cc_norm, cc_power, vectors.sf7.re, vectors.sf7.im, cc_x, cs);
    cc_test_dot();
    memset(cc_power, 0, sizeof cc_power);

    for (int i = 0; i < CT; i++)
        cc_tw[i] = phase(-(float)i / CT);
    for (int n = 0; n < 256; n++)
        co->dechirp[n] = phase(-n * n / 1024.f + n * .25f);
    for (int n = 0; n < 1024; n++) {
        int j = n / 256, t = n % 256, s = j == 0 ? 24 : j == 1 ? 32 : 0;
        float v = (t * t) / 1024.f + (s / 256.f - .25f) * t;
        if (t >= 256 - 2 * s)
            v -= t * .5f;
        co->ref[n] = phase(j < 2 ? -v : v);
    }
    stream_reset();
}
static int coh_stat(unsigned i, uint32_t *v)
{
    if (i < 560 || i >= 570)
        return 0;
    *v = cs[i - 560];
    return 1;
}
/* Exact-length slow-time DFT, Jacobsen interpolation on three complex
 * coefficients as in meshcore-sdr. One estimate per 24-symbol window. */
static void cctest(coherent *co, unsigned at, unsigned k)
{
    pair x[CT], r[CT];
    for (unsigned j = 0; j < CT; j++)
        x[j] = cc_read(co, (co->count + j) % CT, k);
    /* DFT24 = three radix-2 DFT8s followed by eight DFT3s. */
    pair part[24];
    for (int m = 0; m < 3; m++) {
        pair *a = part + 8 * m;
        for (int j = 0; j < 8; j++)
            a[((j & 1) << 2) | (j & 2) | (j >> 2)] = x[3 * j + m];
        for (int h = 1; h <= 4; h *= 2)
            for (int i = 0; i < 8; i += 2 * h)
                for (int j = 0; j < h; j++) {
                    pair v = mul(a[i + j + h], cc_tw[j * (12 / h)]), u = a[i + j];
                    a[i + j] = ccadd(u, v);
                    a[i + j + h] = ccsub(u, v);
                }
    }
    int imax = 0;
    float hi = 0;
    for (int b = 0; b < CT; b++) {
        int j = b & 7;
        pair v = ccadd(part[j], ccadd(mul(part[j + 8], cc_tw[b]), mul(part[j + 16], cc_tw[2 * b % 24])));
        r[b] = v;
        if (powc(v) > hi)
            hi = powc(v), imax = b;
    }
    hi /= CT;
    if (hi < 15 || hi <= (co->busy > 1 ? co->next_value : co->value))
        return;
    /* By Parseval, hi is the energy in the strongest slow-time bin.
     * An isolated impulse puts only 1/24 of its energy there. Require
     * support across the preamble, independently of the absolute level. */
    if (hi < .25f * co->power[k]) {
        co->stats[8]++;
        return;
    }
    pair a = r[(imax + CT - 1) % CT], b = r[imax], c = r[(imax + 1) % CT];
    pair d = ccsub(a, c), e = ccsub(ccscale(b, 2), ccadd(a, c));
    float delta = (d.r * e.r + d.i * e.i) / (powc(e) + 1e-8f);
    if (delta < -.5f)
        delta = -.5f;
    if (delta > .5f)
        delta = .5f;
    if (co->busy > 1) {
        co->next_frac = (imax + delta) / CT;
        co->next_joint = k;
        co->next_value = hi;
        co->next_anchor = at - 23 * 128;
        return;
    }
    co->frac = (imax + delta) / CT;
    co->joint = k;
    co->value = hi;
    co->anchor = at - 23 * 128;
    co->busy = 1;
}
static void search_bins(coherent *co, unsigned start, const int16_t *bins)
{
    if (!co)
        return;
    unsigned t = NOW();
    if (start != co->next) {
        co->count = co->busy = co->last = 0;
        co->next_value = 0;
        co->value = 0;
        memset(co->power, 0, 128 * sizeof(float));
    }
    co->next = start + 128;
    float p = 0;
    for (int i = 0; i < 256; i++)
        p += (float)bins[i] * bins[i];
    float norm = sqrtf(128.f / (p + 1.e-8f));
    unsigned j = co->count % CT;
    for (int k = 0; k < 128; k++) {
        pair v = {bins[2 * k] * norm, bins[2 * k + 1] * norm};
        float old = co->count < CT ? 0 : powc(cc_read(co, j, k));

        co->power[k] += powc(v) - old;
    }
    memcpy(co->ring[j], bins, sizeof co->ring[j]);
    co->norm[j] = norm;
    if (co->count >= CT) {
        unsigned k = co->count & 127u;
        float total = 0;
        for (int z = 0; z < CT; z++)
            total += powc(cc_read(co, z, k));
        co->power[k] = total;
    }
    co->count++;
    if (co->count >= CT && !(co->count % 4) && (!co->last || (int32_t)(start - co->last) > 25 * 128)) {
        float top[CK] = {0};
        int which[CK] = {0};
        for (int k = 0; k < 128; k++) {
            float v = co->power[k];
            if (v <= top[CK - 1])
                continue;
            int b = CK - 1;
            while (b && v > top[b - 1]) {
                top[b] = top[b - 1];
                which[b] = which[b - 1];
                b--;
            }
            which[b] = k;
            top[b] = v;
        }
        for (int i = 0; i < CK && top[i] > 36; i++)
            cctest(co, start, which[i]);
    }
    unsigned dt = NOW() - t;
    co->stats[0] += dt;
    if (dt > co->stats[1])
        co->stats[1] = dt;
}
static inline pair ccget(unsigned at)
{
    unsigned u = archive[ring_index(sample_chip(at))] >> ((at & 1) * 16);
    return (pair){(int8_t)u, (int8_t)(u >> 8)};
}
/* In a dechirped folded symbol the wrap adds half the sampling rate.
 * Two partial sums evaluate every integer carrier hypothesis in O(N). */
static void cclocate(coherent *co, int step)
{
    float bin = co->joint + (step - 8) * .125f;
    pair a = {0}, b = {0}, pre[257];
    pair osc = {1, 0}, inc = phase(-bin / 256.f);
    pre[0] = a;
    for (int n = 0; n < 256; n++) {
        pair w = mul(osc, co->dechirp[n]);
        osc = mul(osc, inc);
        pair v = mul(co->fold[n], w);
        a = ccadd(a, v);
        b = ccadd(b, (n & 1) ? ccscale(v, -1) : v);
        pre[n + 1] = b;
    }
    float base = 2 * (co->frac - bin);
    pair turn = phase(base * .5f);
    int k = (int)floorf(-base * .5f) + 1;
    pair tail = a;
    int prev = 0;
    for (int i = 0; i < 128; i++, k++) {
        float delay = base + 2 * k;
        int stop = (int)delay;
        stop += delay > stop;
        while (prev < stop) {
            pair v = ccsub(pre[prev + 1], pre[prev]);
            tail = ccsub(tail, (prev & 1) ? ccscale(v, -1) : v);
            prev++;
        }
        float scores[2] = {powc(ccadd(tail, mul(pre[stop], turn))),
                           powc(ccadd(ccsub(b, pre[stop]), mul(ccsub(a, tail), turn)))};
        for (int side = 0; side < 2; side++) {
            int m = (k + 128 + 128 * side) & 255;
            if (scores[side] > co->best[m])
                co->best[m] = scores[side], co->delay[m] = delay;
        }
    }
}
static void ccchoose(coherent *co)
{
    memset(co->top, 0, sizeof co->top);
    for (int i = 0; i < 256; i++) {
        float s = co->best[i];
        if (s <= co->top[CF - 1].score)
            continue;
        int j = CF - 1;
        while (j && s > co->top[j - 1].score) {
            co->top[j] = co->top[j - 1];
            j--;
        }
        co->top[j] = (hypothesis){s, i - 128 + co->frac, co->delay[i]};
    }
    co->winner = 0;
    co->make = co->slot = co->h = 0;
}
static void ccverify(coherent *co)
{
    hypothesis h = co->top[co->h];
    int delay = (int)(h.delay + .5f);
    unsigned pos = co->anchor * 2 + delay + (co->slot - 14) * 256;
    /* Each CFO hypothesis shares one reference across all sync locations. */
    if (co->make < 4) {
        unsigned m = co->make++;
        int sync = m == 0 ? 24 : m == 1 ? 32 : 0;
        float frac = h.delay - delay;
        float slope = m < 2 ? frac : -frac;
        pair rot = phase(-h.hz * m + slope * (sync / 256.f - .25f) - slope * frac / 1024);
        pair inc = phase((-h.hz + slope * .5f) / 256);
        pair wrap = phase(-slope * .5f);
        for (int i = 0; i < 256; i++) {
            if (i == 256 - 2 * sync)
                rot = mul(rot, wrap);
            unsigned n = 256 * m + i;
            pair w = mul(co->ref[n], rot);
            int8_t a = (int8_t)(w.r * 126), b = (int8_t)(w.i * 126);
            co->re[2 * n] = a;
            co->re[2 * n + 1] = -b;
            co->im[2 * n] = b;
            co->im[2 * n + 1] = a;
            rot = mul(rot, inc);
        }
        return;
    }
    pair total = {0}, up = {0};
    float power = 0;
    const int8_t *buf = (const int8_t *)archive;
    for (int j = 0; j < 4; j++) {
        unsigned idx = ((ring_index(sample_chip(pos + 8192 + j * 256)) * 2 + (pos & 1)) * 2);
        unsigned left = 4 * history - idx;
        if (left >= 512)
            memcpy(co->x, buf + idx, 512);
        else {
            memcpy(co->x, buf + idx, left);
            memcpy(co->x + left, buf, 512 - left);
        }
        int r = cc_dot512(co->x, co->re + 512 * j);
        int i = cc_dot512(co->x, co->im + 512 * j);
        int p = cc_dot512(co->x, co->x);
        pair z = ccscale((pair){r, i}, (1.f / 125.4f) / sqrtf(p + 1.e-8f));
        if (j < 2)
            up = ccadd(up, z);
        else
            total = ccadd(total, z);
        power += powc(z);
    }
    float val = .5f * powc(up) + .25f * powc(total) + .45f * power;
    val += 15.0f * (h.score / co->top[0].score - 1.f);
    if (val > co->winner) {
        co->winner = val;
        co->carrier = h.hz;
        co->when_chip = sample_chip(pos + (h.delay >= delay));
        co->when = h.delay - delay + (int)(pos - 2 * co->when_chip);
    }
}
static int ccwork(coherent *co)
{
    if (!co->busy)
        return 0;
    /* Work can be preempted between rows. Never read a stale ring position. */
    int32_t age = (int32_t)(archive_stats[4] - co->anchor);
    if (age >= (int32_t)history) {
        co->busy = 0;
        co->value = co->next_value = 0;
        return 1;
    }
    if (co->busy == 1) {
        /* A partial preamble can trigger up to 23 symbols early. Wait through sync. */
        if ((int32_t)(archive_stats[4] - co->anchor) < 62 * 128)
            return 0;
        if (co->residual_search && co->value > 5000) {
            co->last = co->anchor + 36 * 128;
            co->busy = 0;
            co->value = 0;
            return 1;
        }
        co->last = co->anchor + 23 * 128;
        co->stats[2]++;
        co->row = 0;
        co->busy = 2;
        memset(co->fold, 0, sizeof co->fold);
        memset(co->best, 0, sizeof co->best);
    }
    if (co->busy == 2) {
        pair rot = phase(-co->frac * co->row);
        for (int n = 0; n < 256; n++) {
            pair v = ccget(co->anchor * 2 + co->row * 256 + n);
            co->fold[n] = ccadd(co->fold[n], mul(v, rot));
        }
        if (++co->row == CT)
            co->busy = 3, co->index = 0;
    } else if (co->busy == 3) {
        cclocate(co, co->index++);
        if (co->index == 17) {
            ccchoose(co);
            co->busy = 4;
        }
    } else {
        if (co->make < 4) {
            ccverify(co);
            return 1;
        }
        ccverify(co);
        if (++co->slot == 19) {
            co->make = co->slot = 0;
            co->h++;
        }
        if ((co->slot == 0 && co->winner > 40) || co->h >= CF ||
            co->top[co->h].score < .63f * co->top[0].score) {
            if (co->winner > 10) {
                co->stats[3]++;
                (co->residual_search ? residual_offer : air14_offer)(co->when_chip + 4640, co->carrier,
                                                                     co->when, co->winner, co->when_chip, 4,
                                                                     10.f * log10f(co->value / (24 * 128)));
            }
            co->value = 0;
            co->busy = 0;
            if (co->next_value > 0) {
                co->anchor = co->next_anchor;
                co->joint = co->next_joint;
                co->frac = co->next_frac;
                co->value = co->next_value;
                co->next_value = 0;
                co->busy = 1;
            }
        }
    }
    return 1;
}
static int coh_step(void)
{
    if (!co || !co->busy)
        return 0;
    unsigned t = NOW();
    int work = ccwork(co);
    unsigned dt = NOW() - t;
    cs[4] += dt;
    if (dt > cs[5])
        cs[5] = dt;
    return work;
}
void air14_bins(unsigned start, const int16_t *bins) { search_bins(co, start, bins); }
#include "fast_sic.inc"
static int search_busy(void) { return co && co->busy; }
